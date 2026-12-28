//gnss_gui_ppp_tests: the PPP tab's rules, without a display (ctest): the
//daily RINEX files a folder holds, the day and interval in a file's name,
//the day's result file and its state, the command line Process builds, the
//@step progress lines, gnss_ppp's sources file, and the run's
//RESULT_YYYYDDD.json.

#include "geodesy.h"
#include "pppjob.h"
#include "pppplotgeom.h"
#include "timeshown.h"
#include "../../src/gnss/sources.h"

#include <QCoreApplication>
#include <QDate>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimeZone>

#include <cmath>
#include <cstdio>

static int failures=0;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

static void check_list(const QStringList &got,const QStringList &want,const char *what)
{
    if(got==want)return;
    ++failures;
    std::fprintf(stderr,"FAIL %s:\n  got  %s\n  want %s\n",what,
                 qPrintable(got.join('|')),qPrintable(want.join('|')));
}

static void test_days()
{
    QDate d;
    CHECK(pppjob::day_of("AUCK00NZL_R_20263400000_01D_30S_MO.rnx",d));
    CHECK(d==QDate(2026,12,6));
    CHECK(pppjob::day_of("GNSS00XXX_R_20263400000_01D_30S_MO.rnx.gz",d));
    CHECK(d==QDate(2026,12,6));
    //(a leap day)
    CHECK(pppjob::day_of("AUCK00NZL_R_20240600000_01D_30S_MO.rnx",d));
    CHECK(d==QDate(2024,2,29));
    //(day 366 of a year without one)
    CHECK(!pppjob::day_of("AUCK00NZL_R_20263660000_01D_30S_MO.rnx",d));
    //(a short RINEX name: DOY and a two-digit year)
    CHECK(pppjob::day_of("auck3400.26o",d));
    CHECK(d==QDate(2026,12,6));
    CHECK(!pppjob::day_of("notes.rnx",d));
    CHECK(pppjob::day_of("AUCK00NZL_R_20251000000_01D_30S_MO.rnx.gz",d));
    CHECK(d==QDate(2025,4,10));
}

static void test_interval()
{
    CHECK(pppjob::interval_seconds("AUCK00NZL_R_20263400000_01D_30S_MO.rnx")==30);
    CHECK(pppjob::interval_seconds("AUCK00NZL_R_20263400000_01D_01S_MO.rnx")==1);
    CHECK(pppjob::interval_seconds("AUCK00NZL_R_20263400000_01D_15M_MO.rnx")==900);
    CHECK(pppjob::interval_seconds("AUCK00NZL_R_20263400000_01D_MO.rnx")==-1);
    //(a day's 30 s observations: 2876 epochs of a nearly full day)
    CHECK(std::fabs(pppjob::hours_used(2876,30)-23.9667)<0.001);
    CHECK(pppjob::hours_used(0,30)<0);
    CHECK(pppjob::hours_used(10,-1)<0);
}

static void test_files()
{
    QTemporaryDir tmp;
    CHECK(tmp.isValid());
    if(!tmp.isValid())return;
    const QString dir=tmp.path();
    const QDateTime day1(QDate(2026,12,6),QTime(12,0),Qt::UTC);
    const QDateTime day2(QDate(2026,12,5),QTime(12,0),Qt::UTC);
    auto make=[&](const QString &name,const QDateTime &when)
    {
        const QString p=QDir(dir).filePath(name);
        QFile f(p);
        if(!f.open(QIODevice::WriteOnly))return false;
        f.write("x");
        f.close();
        QFile g(p);
        if(!g.open(QIODevice::ReadWrite))return false;
        const bool ok=g.setFileTime(when,QFileDevice::FileModificationTime);
        g.close();
        return ok;
    };
    CHECK(make("AAAA00NZL_R_20263400000_01D_30S_MO.rnx",day1));
    CHECK(make("BBBB00NZL_R_20263390000_01D_30S_MO.rnx.gz",day2));
    CHECK(make("notes.txt",day1));
    const QVector<pppjob::DayFile> fs=pppjob::day_files(dir);
    CHECK(fs.size()==2);
    if(fs.size()==2)
    {
        CHECK(fs[0].name=="AAAA00NZL_R_20263400000_01D_30S_MO.rnx");
        CHECK(fs[1].name=="BBBB00NZL_R_20263390000_01D_30S_MO.rnx.gz");
        CHECK(fs[0].bytes==1);
    }
    //(a folder that isn't there, and no folder at all: nothing, never the
    //one the GUI was started in)
    CHECK(pppjob::day_files(QDir(dir).filePath("not-there")).isEmpty());
    CHECK(pppjob::day_files("").isEmpty());
}

static void test_epochs()
{
    QTemporaryDir tmp;
    CHECK(tmp.isValid());
    if(!tmp.isValid())return;
    const QString plain=QDir(tmp.path()).filePath("AUCK00NZL_R_20263400000_01D_30S_MO.rnx");
    QFile f(plain);
    CHECK(f.open(QIODevice::WriteOnly|QIODevice::Text));
    f.write("     3.05           OBSERVATION DATA    M (MIXED)\n"
            "SYS / # / OBS TYPES\n"
            "> 2026 12 06 00 00  0.0000000  0 18\n"
            "G01  12345678.123\n"
            "> 2026 12 06 00 00 30  0.0000000  0 18\n"
            "> 2026 12 06 00 01  0.0000000  0 18\n");
    f.close();
    CHECK(pppjob::count_epochs(plain)==3);
    //(a gzipped file: not unzipped here, unknown)
    const QString gz=QDir(tmp.path()).filePath("X.rnx.gz");
    QFile g(gz);
    CHECK(g.open(QIODevice::WriteOnly));
    g.write("not really gzip");
    g.close();
    CHECK(pppjob::count_epochs(gz)==-1);
    CHECK(pppjob::count_epochs(QDir(tmp.path()).filePath("not-there.rnx"))==-1);
}

static void test_commands()
{
    check_list(pppjob::fetch_args(QDate(2026,12,6),"/tmp/cache","auto"),
               {"fetch","--from","2026-12-06","--days","1","--set","auto","--cache","/tmp/cache"},
               "fetch_args");
    check_list(pppjob::run_args("/d/AUCK00NZL_R_20263400000_01D_30S_MO.rnx","/tmp/cache","/tmp/cache/results","wum-fin",false,false),
               {"run","--obs","/d/AUCK00NZL_R_20263400000_01D_30S_MO.rnx","--cache","/tmp/cache",
                "--set","wum-fin","--progress","--ar","--out","/tmp/cache/results"},
               "run_args");
    //(the LC29H's signals, the cache only, and an explicit sources file)
    check_list(pppjob::run_args("/d/day.rnx","/c","/c/results","auto",true,true,"/c/sources.conf",true),
               {"run","--obs","/d/day.rnx","--cache","/c","--set","auto","--progress",
                "--sources","/c/sources.conf","--cache-only","--l5","--bds","--ar","--out","/c/results"},
               "run_args with every switch");
    //(the antenna, the ARP height and a non-default mask; and only one signal)
    check_list(pppjob::run_args("/d/day.rnx","/c","/c/results","wum-fin",false,true,
                                QString(),false,"LEIAR25.R4 NONE",123.456,5.0),
               {"run","--obs","/d/day.rnx","--cache","/c","--set","wum-fin","--progress",
                "--bds","--ar","--antenna","LEIAR25.R4 NONE","--arp-height","123.456","--mask","5",
                "--out","/c/results"},
               "run_args with antenna, ARP height and mask");
    //(the default mask is left off; an empty antenna and height too)
    CHECK(!pppjob::run_args("/d/d.rnx","/c","/o","auto",false,false).contains("--mask"));
    CHECK(!pppjob::run_args("/d/d.rnx","/c","/o","auto",false,false).contains("--antenna"));
    CHECK(!pppjob::run_args("/d/d.rnx","/c","/o","auto",false,false).contains("--arp-height"));
    //(a re-process keeping the products the better set replaced)
    check_list(pppjob::run_args("/d/day.rnx","/c","/c/results","wum-rap",true,true,
                                "/c/sources.conf",true,QString(),qQNaN(),10.0,true),
               {"run","--obs","/d/day.rnx","--cache","/c","--set","wum-rap","--progress",
                "--sources","/c/sources.conf","--cache-only","--keep-superseded","--l5","--bds","--ar",
                "--out","/c/results"},
               "run_args with keep_superseded");
    CHECK(!pppjob::run_args("/d/d.rnx","/c","/o","auto",false,false).contains("--keep-superseded"));
    //("Process again anyway": --force; else never (9 Dec 2026))
    CHECK(!pppjob::run_args("/d/d.rnx","/c","/o","auto",true,true).contains("--force"));
    check_list(pppjob::run_args("/d/day.rnx","/c","/c/results","auto",false,false,QString(),false,QString(),
                                qQNaN(),10.0,false,true,gnss::ppp_nrt_predicted_hours_default,true),
               {"run","--obs","/d/day.rnx","--cache","/c","--set","auto","--progress","--force","--ar",
                "--out","/c/results"},
               "run_args with force");
    //(ambiguity resolution: on by default, as gnss_ppp's own; Off is said,
    //since gnss_ppp's default is on)
    CHECK(pppjob::run_args("/d/d.rnx","/c","/o","auto",true,true).contains("--ar"));
    CHECK(!pppjob::run_args("/d/d.rnx","/c","/o","auto",true,true).contains("off"));
    {
        const QStringList off=pppjob::run_args("/d/d.rnx","/c","/o","auto",true,true,QString(),false,QString(),
                                               qQNaN(),10.0,false,false);
        const int at=off.indexOf("--ar");
        CHECK((at>=0)&&(at+1<off.size())&&(off[at+1]=="off"));
    }
    //(a near-real-time run's predicted part (Settings, PPP): the default
    //(ppp_limits.h, gnss_ppp's own) left off, any other said, 0 included)
    {
        CHECK(!pppjob::run_args("/d/d.rnx","/c","/o","auto",true,true).contains("--predicted-hours"));
        CHECK(!pppjob::run_args("/d/d.rnx","/c","/o","auto",true,true,QString(),false,QString(),qQNaN(),10.0,false,true,
                                gnss::ppp_nrt_predicted_hours_default).contains("--predicted-hours"));
        for(double h:{0.0,1.5,24.0})
        {
            const QStringList a=pppjob::run_args("/d/d.rnx","/c","/o","auto",true,true,QString(),false,QString(),
                                                 qQNaN(),10.0,false,true,h);
            const int at=a.indexOf("--predicted-hours");
            CHECK((at>=0)&&(at+1<a.size())&&(a[at+1]==QString::number(h,'g',12))&&(a.last()=="/o"));
        }
    }
    {
        //(the RESULT's ar block: fixed or float with the counts, for the
        //Result column's Ambiguities row; none when the run didn't ask)
        const QByteArray fixed="{\"solution\": {\"xyz\": [1, 2, 3], \"sigma_enu\": [0.001, 0.001, 0.002]},"
                               " \"ar\": {\"state\": \"fixed\", \"why\": \"\", \"wide_lanes\": 70, \"narrow_lanes\": 61,"
                               " \"candidates\": 64, \"single_differences\": 64, \"arcs\": 90, \"eligible\": 72,"
                               " \"ratio\": 12.34, \"success\": 1.0}}";
        const QByteArray flt="{\"solution\": {\"xyz\": [1, 2, 3], \"sigma_enu\": [0.001, 0.001, 0.002]},"
                             " \"ar\": {\"state\": \"float\", \"why\": \"the products have no phase biases\"}}";
        const QByteArray none="{\"solution\": {\"xyz\": [1, 2, 3], \"sigma_enu\": [0.001, 0.001, 0.002]}}";
        pppjob::Result a,b,c;
        QString e;
        CHECK(pppjob::parse_result(fixed,a,e)&&pppjob::parse_result(flt,b,e)&&pppjob::parse_result(none,c,e));
        CHECK(pppjob::ambiguities_text(a)=="fixed: 61 of 64 narrow lanes, 70 of 72 wide lanes (ratio 12.3)");
        CHECK(pppjob::ambiguities_text(b)=="float: the products have no phase biases");
        CHECK(pppjob::ambiguities_text(c).isEmpty());
    }
    {
        //(what the 1 sigma is: gnss_ppp's block sigma from 8 Dec 2026, said
        //as the day's own estimate without the products' day-to-day errors;
        //an older result's k-scaled or formal one said as optimistic)
        const QByteArray blocks="{\"solution\": {\"xyz\": [1, 2, 3], \"sigma_enu\": [0.001, 0.001, 0.003],"
                                " \"sigma_kind\": \"blocks\", \"sigma_block_minutes\": 60, \"sigma_blocks\": 24,"
                                " \"sigma_scale\": 31.2}}";
        const QByteArray older="{\"solution\": {\"xyz\": [1, 2, 3], \"sigma_enu\": [0.001, 0.001, 0.003],"
                               " \"sigma_scale\": 31.2, \"sigma_formal_enu\": [0.0002, 0.0002, 0.0005]}}";
        const QByteArray oldest="{\"solution\": {\"xyz\": [1, 2, 3], \"sigma_enu\": [0.001, 0.001, 0.003]}}";
        pppjob::Result a,b,c;
        QString e;
        CHECK(pppjob::parse_result(blocks,a,e)&&pppjob::parse_result(older,b,e)&&pppjob::parse_result(oldest,c,e));
        CHECK((a.sigma_kind=="blocks")&&(a.sigma_block_minutes==60.0)&&(std::fabs(a.sigma_scale-31.2)<1e-9));
        CHECK(b.sigma_kind.isEmpty()&&std::isnan(c.sigma_scale));
        const QString ta=pppjob::sigma_tooltip(a),tb=pppjob::sigma_tooltip(b),tc=pppjob::sigma_tooltip(c);
        CHECK(ta.contains("day's own estimate")&&ta.contains("60-minute blocks")&&ta.contains("day to day")&&
              ta.contains("can't see them"));
        CHECK(tb.contains("before 8 December 2026")&&tb.contains("k 31.2")&&tb.contains("optimistic"));
        CHECK(tc.startsWith("The formal 1 sigma")&&tc.contains("far too small"));
        //(the blocks said: 24 of them, in the tooltip and the note beside the
        //numbers)
        CHECK((a.sigma_blocks==24)&&ta.contains("(24 of them)")&&(pppjob::sigma_note(a)=="24 hour blocks"));
        CHECK(pppjob::sigma_note(b)=="the formal one times √k, from before 8 Dec 2026");
        //(a session inside one clock hour: one block, too few alone, so
        //gnss_ppp gives the larger of it and the formal one times sqrt(k)
        //(here the k one: one block's comes out nought) and says so)
        const QByteArray one="{\"solution\": {\"xyz\": [1, 2, 3], \"sigma_enu\": [0.12, 0.10, 0.40],"
                             " \"sigma_kind\": \"larger\", \"sigma_block_minutes\": 60, \"sigma_blocks\": 1,"
                             " \"sigma_blocks_needed\": 8, \"sigma_scale\": 9.5, \"sigma_k_enu\": [0.12, 0.10, 0.40]}}";
        //(the same session from a build of 8 Dec morning: the block sigma from its one block, nought)
        const QByteArray morning="{\"solution\": {\"xyz\": [1, 2, 3], \"sigma_enu\": [0.000001, 0.000001, 0.000002],"
                                 " \"sigma_kind\": \"blocks\", \"sigma_block_minutes\": 60, \"sigma_blocks\": 1,"
                                 " \"sigma_scale\": 9.5, \"sigma_k_enu\": [0.12, 0.10, 0.40]}}";
        pppjob::Result d,m;
        CHECK(pppjob::parse_result(one,d,e)&&pppjob::parse_result(morning,m,e));
        CHECK((d.sigma_blocks==1)&&(d.sigma_blocks_needed==8)&&(std::fabs(d.sigma_k_enu[2]-0.40)<1e-12));
        const QString td=pppjob::sigma_tooltip(d),tm=pppjob::sigma_tooltip(m);
        CHECK(td.startsWith("The larger, in each of east, north and up,")&&td.contains("in 1 hour block and the formal 1 sigma")&&
              td.contains("needs 8 blocks or more")&&td.contains("k 9.5"));
        CHECK(pppjob::sigma_note(d)=="1 hour block, too few alone: the larger of it and the formal one times √k");
        CHECK(!pppjob::sigma_outdated(d)&&!pppjob::sigma_from_too_few(d));
        CHECK(tm.contains("too few")&&tm.contains("process the day again"));
        CHECK(pppjob::sigma_from_too_few(m)&&pppjob::sigma_outdated(m));
        CHECK(pppjob::sigma_note(m)=="1 hour block, too few: may be far too small");
        //(what a day is weighed by: its own, never under its formal one times
        //sqrt(k): the morning build's nought weighed as 0.12, 0.10, 0.40 m)
        double w[3],wa[3];
        pppjob::weight_sigma(m,w);
        pppjob::weight_sigma(a,wa);
        CHECK((w[0]==0.12)&&(w[1]==0.10)&&(w[2]==0.40)&&(wa[0]==0.001)&&(wa[2]==0.003));
    }
    //(the background check: the same cache, set and sources as runs)
    check_list(pppjob::check_args("/d/AUCK00NZL_R_20263400000_01D_30S_MO.rnx","/tmp/cache",
                                  "auto","/tmp/cache/sources.conf"),
               {"check","--obs","/d/AUCK00NZL_R_20263400000_01D_30S_MO.rnx",
                "--cache","/tmp/cache","--set","auto","--sources","/tmp/cache/sources.conf"},
               "check_args");
    check_list(pppjob::check_args("/d/day.rnx","/c","wum-nrt"),
               {"check","--obs","/d/day.rnx","--cache","/c","--set","wum-nrt"},
               "check_args without sources");
    //(the look from the markers an earlier one fetched: no network)
    check_list(pppjob::check_args("/d/day.rnx","/c","auto",QString(),true),
               {"check","--obs","/d/day.rnx","--cache","/c","--set","auto","--cache-only"},
               "check_args from the cache");
    CHECK(pppjob::results_dir("/c")=="/c/results");
    CHECK(pppjob::sources_file("/c")=="/c/sources.conf");
    CHECK(pppjob::absolute_dir("~/x")==QDir::homePath()+"/x");
    CHECK(pppjob::absolute_dir("").isEmpty());
}

static void test_conversions()
{
    //(a place there and back: the receiver's coords.h's formulas)
    const double lat0=-37.0,lon0=175.0,h0=20.0;
    double x=0,y=0,z=0;
    geodesy::lla_to_ecef(lat0,lon0,h0,x,y,z);
    double lat=0,lon=0,h=0;
    geodesy::ecef_to_lla(x,y,z,lat,lon,h);
    CHECK(std::fabs(lat-lat0)<1e-9);
    CHECK(std::fabs(lon-lon0)<1e-9);
    CHECK(std::fabs(h-h0)<1e-4);
    //(0.012 m east, 0.003 m south and 0.021 m up from there: the same back)
    const double e=0.012,n=-0.003,u=0.021,pi=3.14159265358979323846;
    const double la=lat0*pi/180,lo=lon0*pi/180;
    const double sl=std::sin(la),cl=std::cos(la),so=std::sin(lo),co=std::cos(lo);
    const double dx=-so*e-sl*co*n+cl*co*u;
    const double dy=co*e-sl*so*n+cl*so*u;
    const double dz=cl*n+sl*u;
    double de=0,dn=0,du=0;
    geodesy::ecef_to_enu(x+dx,y+dy,z+dz,lat0,lon0,h0,de,dn,du);
    //(the metres are large numbers: a nanometre is as close as doubles go)
    CHECK(std::fabs(de-e)<1e-9);
    CHECK(std::fabs(dn-n)<1e-9);
    CHECK(std::fabs(du-u)<1e-9);
}

static void test_settings()
{
    QTemporaryDir tmp;
    CHECK(tmp.isValid());
    if(!tmp.isValid())return;
    const QString ini=QDir(tmp.path()).filePath("settings.ini");
    //(a fresh store: the PPP page's defaults; the station follows the
    //receiver's daily RINEX folder)
    {
        QSettings st(ini,QSettings::IniFormat);
        st.clear();
        st.setValue("run/obs_daily","/daily/from/the/receiver");
        st.sync();
    }
    QSettings st(ini,QSettings::IniFormat);
    pppjob::Settings s=pppjob::load_settings(st);
    CHECK(s.station_dir=="/daily/from/the/receiver");
    CHECK(s.cache_dir==pppjob::default_cache_dir());
    CHECK(s.set=="auto");
    CHECK(!s.cache_only);
    CHECK(s.signals_mode=="auto");
    CHECK(s.antenna.isEmpty());
    CHECK(!std::isfinite(s.arp_height));
    CHECK(s.mask==10.0||std::fabs(s.mask-10.0)<1e-12);
    //(the two product ticks: superseded products kept is off, automatic
    //re-processing when better products are out is on)
    CHECK(!s.keep_superseded);
    CHECK(s.auto_upgrade);
    //(an empty stored station is the same default)
    {
        QSettings empty(ini,QSettings::IniFormat);
        empty.setValue("ppp/station_dir",QString());
        empty.sync();
        CHECK(pppjob::load_settings(empty).station_dir=="/daily/from/the/receiver");
    }
    CHECK(s.station_same);
    //(everything, written and read back; the empty ARP height too. A
    //station of its own: the tick off)
    s.station_dir="/d/rinex";
    s.station_same=false;
    s.cache_dir="/d/cache";
    s.set="wum-fin";
    s.cache_only=true;
    s.signals_mode="lc29h";
    s.antenna="LEIAR25.R4 NONE";
    s.arp_height=1.234;
    s.mask=7.5;
    s.keep_superseded=true;
    s.auto_upgrade=false;
    pppjob::save_settings(st,s);
    st.sync();
    QSettings st2(ini,QSettings::IniFormat);
    pppjob::Settings b=pppjob::load_settings(st2);
    CHECK(b.station_dir==s.station_dir);
    CHECK(!b.station_same);
    CHECK(b.cache_dir==s.cache_dir);
    CHECK(b.set==s.set);
    CHECK(b.cache_only==s.cache_only);
    CHECK(b.signals_mode==s.signals_mode);
    CHECK(b.antenna==s.antenna);
    CHECK(std::fabs(b.arp_height-1.234)<1e-12);
    CHECK(std::fabs(b.mask-7.5)<1e-12);
    CHECK(b.keep_superseded);
    CHECK(!b.auto_upgrade);
    b.arp_height=qQNaN();
    pppjob::save_settings(st2,b);
    st2.sync();
    QSettings st3(ini,QSettings::IniFormat);
    CHECK(!std::isfinite(pppjob::load_settings(st3).arp_height));
    //(ambiguity resolution: on by default; Off kept once the user chose it;
    //an "off" saved without a choice (the old default written back) takes
    //the new default)
    CHECK(s.ar=="auto");
    {
        QSettings a(ini,QSettings::IniFormat);
        a.clear();
        a.setValue("ppp/ar","off");
        a.sync();
        CHECK(pppjob::load_settings(a).ar=="auto");
        pppjob::Settings off=pppjob::load_settings(a);
        off.ar="off";
        pppjob::save_settings(a,off);
        a.sync();
        QSettings b2(ini,QSettings::IniFormat);
        CHECK(pppjob::load_settings(b2).ar=="off");
        pppjob::Settings on=pppjob::load_settings(b2);
        on.ar="auto";
        pppjob::save_settings(b2,on);
        b2.sync();
        QSettings c2(ini,QSettings::IniFormat);
        CHECK(pppjob::load_settings(c2).ar=="auto");
        CHECK(!c2.value("ppp/ar_chosen").toBool());
    }
    //(before the signals choice: the LC29H switch off was GPS only)
    {
        QSettings old(ini,QSettings::IniFormat);
        old.clear();
        old.setValue("ppp/l5_bds",false);
        old.sync();
        CHECK(pppjob::load_settings(old).signals_mode=="gps");
        old.setValue("ppp/l5_bds",true);
        CHECK(pppjob::load_settings(old).signals_mode=="auto");
    }
    //(the tab's one line)
    pppjob::Settings sum;
    sum.cache_dir="/tmp/c";
    sum.set="auto";
    sum.signals_mode="auto";
    CHECK(pppjob::settings_summary(sum)
          =="Products: Auto (best available) · signals: from the file");
    sum.signals_mode="lc29h";
    CHECK(pppjob::settings_summary(sum).endsWith("signals: LC29H set (L5 + BeiDou)"));
    sum.signals_mode="gps";
    CHECK(pppjob::settings_summary(sum).endsWith("signals: GPS only"));
    sum.cache_only=true;
    CHECK(pppjob::settings_summary(sum).endsWith("· cache only (no downloads)"));
    sum.ar="off";
    CHECK(pppjob::settings_summary(sum).endsWith("· ambiguities not fixed (float only)"));

    //(the sources file in a scratch cache: written and read back, and the
    //defaults when there is none)
    const QString cache=QDir(tmp.path()).filePath("cache");
    QString err;
    CHECK(pppjob::save_sources_file(cache,pppjob::default_sources(),err));
    CHECK(err.isEmpty());
    const QVector<pppjob::SourceRule> rules=pppjob::load_sources_file(cache,err);
    CHECK(err.isEmpty());
    CHECK(rules.size()==pppjob::default_sources().size());
    CHECK(!rules.isEmpty()&&rules.front().kind=="SP3"&&rules.front().set=="wum-fin");
    CHECK(pppjob::load_sources_file(QDir(tmp.path()).filePath("none"),err).size()>30);
    CHECK(!pppjob::save_sources_file("",rules,err));
    CHECK(!err.isEmpty());

    //(the signals from a RINEX 3 header's OBS TYPES)
    auto write_header=[&](const QString &name,const QString &codes)->QString
    {
        const QString p=QDir(tmp.path()).filePath(name);
        QFile f(p);
        if(!f.open(QIODevice::WriteOnly|QIODevice::Text))return QString();
        QString h;
        h+="     3.05           OBSERVATION DATA    M (MIXED)           RINEX VERSION / TYPE\n";
        h+=codes.leftJustified(60,' ')+"SYS / # / OBS TYPES\n";
        h+="                                                            END OF HEADER\n";
        f.write(h.toUtf8());
        f.close();
        return p;
    };
    //(L5 but no BeiDou)
    const QString l5=write_header("l5.rnx","G   10 C1C L1C C5Q L5Q D1C D5Q S1C S5Q C2W L2W");
    CHECK(!l5.isEmpty());
    pppjob::SignalFlags f=pppjob::signals_for(l5,"auto");
    CHECK(f.l5&&!f.bds);
    //(BeiDou's B1I and B2a)
    const QString bds=write_header("bds.rnx","C    8 C2I L2I C5P L5P D2I D5P S2I S5P");
    CHECK(!bds.isEmpty());
    f=pppjob::signals_for(bds,"auto");
    CHECK(f.l5&&f.bds);
    //(GPS L1 only)
    const QString l1=write_header("l1.rnx","G    4 C1C L1C C2W L2W");
    CHECK(!l1.isEmpty());
    f=pppjob::signals_for(l1,"auto");
    CHECK(!f.l5&&!f.bds);
    //(OBS TYPES across a continuation line: its blank label keeps the block)
    const QString cont=QDir(tmp.path()).filePath("cont.rnx");
    {
        QFile cf(cont);
        CHECK(cf.open(QIODevice::WriteOnly|QIODevice::Text));
        auto line=[](const QString &left,const QString &label)
        {
            return (left.leftJustified(60,' ')+label+"\n").toUtf8();
        };
        cf.write(line("     3.05           OBSERVATION DATA    M (MIXED)","RINEX VERSION / TYPE"));
        cf.write(line("G    6 C1C L1C C2W L2W","SYS / # / OBS TYPES"));
        cf.write(line("     C5Q L5Q D5Q S5Q",""));
        cf.write(line("","END OF HEADER"));
    }
    f=pppjob::signals_for(cont,"auto");
    CHECK(f.l5&&!f.bds);
    //(the manual choices; a header that can't be read: both, as before)
    f=pppjob::signals_for(l1,"lc29h");
    CHECK(f.l5&&f.bds);
    f=pppjob::signals_for(bds,"gps");
    CHECK(!f.l5&&!f.bds);
    f=pppjob::signals_for(QDir(tmp.path()).filePath("none.rnx"),"auto");
    CHECK(f.l5&&f.bds);
}

//(the folder PPP processes: the receiver's daily folder (where the
//receiver, started in the home folder, puts it) unless a folder of its own
//is chosen; and settings from before the tick come through as they were)
static void test_station()
{
    auto native=[](const QString &p){return QDir::toNativeSeparators(p);};
    const QString home=QDir::homePath();
    //(where the receiver puts a name: as given when absolute, else in the
    //home folder it's started in; no shell, so "~" is a folder's name)
    CHECK(pppjob::receiver_path("").isEmpty());
    CHECK(pppjob::receiver_path("/a/b/../c.rnx")==native("/a/c.rnx"));
    CHECK(pppjob::receiver_path("sdrplay_obs.rnx")==native(home+"/sdrplay_obs.rnx"));
    CHECK(pppjob::receiver_path("out/csv")==native(home+"/out/csv"));
    CHECK(pppjob::receiver_path("~/x.rnx")==native(home+"/~/x.rnx"));
    //(the daily folder: as typed, trimmed, else Documents' gnss_rinex)
    CHECK(pppjob::receiver_daily_dir("")==native(pppjob::default_station_dir()));
    CHECK(pppjob::receiver_daily_dir("   ")==native(pppjob::default_station_dir()));
    CHECK(pppjob::receiver_daily_dir(" rinex ")==native(home+"/rinex"));
    CHECK(pppjob::receiver_daily_dir("/data/rinex/")==native("/data/rinex"));
    //(the same folder however it's written; "~" is the home folder on the
    //PPP side, as absolute_dir has it)
    CHECK(pppjob::same_dir("/a/b","/a/b/"));
    CHECK(pppjob::same_dir("/a/b","/a/./b"));
    CHECK(pppjob::same_dir("/a/b","/a/c/../b"));
    CHECK(!pppjob::same_dir("/a/b","/a/c"));
    CHECK(!pppjob::same_dir("",""));
    CHECK(!pppjob::same_dir("/a/b",""));
    CHECK(pppjob::same_dir("~/rinex",home+"/rinex"));

    QTemporaryDir tmp;
    CHECK(tmp.isValid());
    if(!tmp.isValid())return;
    const QString ini=QDir(tmp.path()).filePath("station.ini");
    auto store=[&](const QList<QPair<QString,QVariant>> &kv)
    {
        QSettings st(ini,QSettings::IniFormat);
        st.clear();
        for(const auto &x:kv)st.setValue(x.first,x.second);
        st.sync();
    };
    auto load=[&]
    {
        QSettings st(ini,QSettings::IniFormat);
        return pppjob::load_settings(st);
    };
    const QString rx="/daily/from/the/receiver";
    //(before the tick (no ppp/station_same): nothing stored is the
    //receiver's folder, followed)
    store({{"run/obs_daily",rx}});
    pppjob::Settings a=load();
    CHECK(a.station_same&&(a.station_dir==native(rx)));
    //(the receiver's folder stored, written another way: the tick on, the
    //text kept as it was)
    store({{"run/obs_daily",rx},{"ppp/station_dir",rx+"/"}});
    a=load();
    CHECK(a.station_same&&(a.station_dir==rx+"/"));
    //(an empty one: the receiver's)
    store({{"run/obs_daily",rx},{"ppp/station_dir",QString()}});
    a=load();
    CHECK(a.station_same&&(a.station_dir==native(rx)));
    //(another folder: its own, as it was)
    store({{"run/obs_daily",rx},{"ppp/station_dir","/elsewhere/rinex"}});
    a=load();
    CHECK(!a.station_same&&(a.station_dir=="/elsewhere/rinex"));
    //(the user's 07n settings: daily files on, their folder left empty (the
    //default), and the PPP page's OK having saved that default as the
    //station: the tick on, the folder and its text as they were)
    store({{"run/obs_daily_on",true},{"run/obs_daily",QString()},{"ppp/station_dir",pppjob::default_station_dir()}});
    a=load();
    CHECK(a.station_same&&(a.station_dir==pppjob::default_station_dir()));
    //(with the tick on, the receiver's folder is followed as it changes;
    //off, the folder of its own stays)
    store({{"run/obs_daily","/new/daily"},{"ppp/station_same",true},{"ppp/station_dir",rx}});
    a=load();
    CHECK(a.station_same&&(a.station_dir==native("/new/daily")));
    store({{"run/obs_daily","/new/daily"},{"ppp/station_same",false},{"ppp/station_dir",rx}});
    a=load();
    CHECK(!a.station_same&&(a.station_dir==rx));
    //(off with no folder: the receiver's, as an empty one always was)
    store({{"run/obs_daily",rx},{"ppp/station_same",false},{"ppp/station_dir",QString()}});
    a=load();
    CHECK(!a.station_same&&(a.station_dir==native(rx)));
    //(written and read back, both ways)
    {
        store({{"run/obs_daily",rx}});
        QSettings st(ini,QSettings::IniFormat);
        pppjob::Settings s=pppjob::load_settings(st);
        s.station_same=false;
        s.station_dir="/own/folder";
        pppjob::save_settings(st,s);
        st.sync();
        a=load();
        CHECK(!a.station_same&&(a.station_dir=="/own/folder"));
        s.station_same=true;
        s.station_dir=native(rx);
        pppjob::save_settings(st,s);
        st.sync();
        a=load();
        CHECK(a.station_same&&(a.station_dir==native(rx)));
    }
    //(the PPP tab's own choice: the receiver's folder, or nothing, follows
    //it; any other is a folder of its own)
    {
        store({{"run/obs_daily",rx}});
        QSettings st(ini,QSettings::IniFormat);
        pppjob::Settings s=pppjob::load_settings(st);
        pppjob::choose_station(st,s,"/somewhere/else");
        CHECK(!s.station_same&&(s.station_dir=="/somewhere/else"));
        CHECK(!pppjob::load_settings(st).station_same);
        CHECK(pppjob::load_settings(st).station_dir=="/somewhere/else");
        pppjob::choose_station(st,s,rx+"/");
        CHECK(s.station_same&&(s.station_dir==rx+"/"));
        CHECK(pppjob::load_settings(st).station_same);
        pppjob::choose_station(st,s,"  ");
        CHECK(s.station_same&&(s.station_dir==native(rx)));
        CHECK(pppjob::load_settings(st).station_dir==native(rx));
    }
}

static const char *const full_result=
    "{\"solution\": {\"xyz\": [-4771234.5678, 412345.6789, -4123456.789],"
    " \"sigma_enu\": [0.0012, 0.0009, 0.0054], \"date\": \"2026-12-06\","
    " \"station\": \"GNSS\", \"n_epochs\": 2876, \"n_arcs\": 40, \"n_arcs_used\": 32,"
    " \"n_rejected\": 7, \"iterations\": 3, \"sigma0\": 1.030878},"
    " \"extra\": {\"set\": \"wum-fin\", \"frame\": \"arp\","
    " \"isb_galileo\": 9.834483, \"isb_beidou\": -14.701775,"
    " \"sp3\": \"/c/2026/340/WUM0MGXNRT_20263391400_02D_05M_ORB.SP3\","
    " \"clk\": \"/c/2026/340/WUM0MGXNRT_20263391400_02D_30S_CLK.CLK\","
    " \"erp\": \"/c/2026/340/WUM0MGXNRT_20263391400_02D_01D_ERP.ERP\","
    " \"system\": {\"G\": 9, \"E\": 7, \"C\": 16},"
    " \"systems\": [\"gps\", \"gal\", \"bds\"]}}";

//(the data's last epoch: the result's extra.last_epoch, and a plain RINEX
//file's own last epoch line read from its end)
static void test_last_epoch()
{
    pppjob::Result r;
    QString err;
    QByteArray j(full_result);
    CHECK(pppjob::parse_result(j,r,err));
    CHECK(!r.last_epoch.isValid());
    j.replace("\"systems\": [","\"last_epoch\": \"2026-12-06T18:41:00\", \"systems\": [");
    CHECK(pppjob::parse_result(j,r,err));
    CHECK(r.last_epoch==QDateTime(QDate(2026,12,6),QTime(18,41),Qt::UTC));
    QTemporaryDir tmp;
    CHECK(tmp.isValid());
    if(!tmp.isValid())return;
    const QString f=QDir(tmp.path()).filePath("GNSS00XXX_R_20263400000_01D_30S_MO.rnx");
    {
        QFile o(f);
        CHECK(o.open(QIODevice::WriteOnly));
        QByteArray body="     3.04           OBSERVATION DATA    M                   RINEX VERSION / TYPE\n"
                        "                                                            END OF HEADER\n";
        for(int k=0;k<3000;k++)
            body+=QString("> 2026 12 06 %1 %2  0.0000000  0  1\nG01  21000000.000  110000000.000 8\n")
                      .arg(8+k/120,2,10,QChar('0')).arg((k/2)%60,2,10,QChar('0')).toLatin1();
        body+="> 2026 12 06 18 41 30.0000000  0  1\nG01  21000000.000  110000000.000 8\n";
        o.write(body);
    }
    CHECK(pppjob::rinex_last_epoch(f)==QDateTime(QDate(2026,12,6),QTime(18,41,30),Qt::UTC));
    CHECK(!pppjob::rinex_last_epoch(f+".gz").isValid());
    CHECK(!pppjob::rinex_last_epoch(QDir(tmp.path()).filePath("none.rnx")).isValid());
}

static void test_plot_geometry()
{
    //(a mm-level solution: 6 sigma is under 2.4 cm, so a 3 cm half width on
    //a 1 cm grid: the ellipse fills the middle, not a dot)
    pppplotgeom::Scale s=pppplotgeom::plan_scale(0.003963,0.00188);
    CHECK(std::fabs(s.half-0.03)<1e-9);
    CHECK(std::fabs(s.step-0.01)<1e-9);
    //(a good solution never gets a grid finer than a centimetre)
    s=pppplotgeom::plan_scale(0.0005,0.0005);
    CHECK(std::fabs(s.half-0.02)<1e-9);
    CHECK(std::fabs(s.step-0.01)<1e-9);
    s=pppplotgeom::plan_scale(0.005,0.005);
    CHECK(std::fabs(s.half-0.03)<1e-9);
    CHECK(std::fabs(s.step-0.01)<1e-9);
    //(larger sigmas: the 1-2-5 step grows)
    s=pppplotgeom::plan_scale(0.01,0.01);
    CHECK(std::fabs(s.half-0.06)<1e-9);
    CHECK(std::fabs(s.step-0.02)<1e-9);
    s=pppplotgeom::plan_scale(0.05,0.01);
    CHECK(std::fabs(s.half-0.3)<1e-9);
    CHECK(std::fabs(s.step-0.1)<1e-9);
    //(no usable sigma: the minimum scale, not a division by zero)
    s=pppplotgeom::plan_scale(qQNaN(),0);
    CHECK(std::fabs(s.half-0.02)<1e-9);
    CHECK(std::fabs(s.step-0.01)<1e-9);
    //(bearings: degrees from north, 0=N 90=E; one that's up-left)
    CHECK(std::fabs(pppplotgeom::bearing_deg(0,1)-0.0)<1e-9);
    CHECK(std::fabs(pppplotgeom::bearing_deg(1,0)-90.0)<1e-9);
    CHECK(std::fabs(pppplotgeom::bearing_deg(0,-1)-180.0)<1e-9);
    CHECK(std::fabs(pppplotgeom::bearing_deg(-1,0)-270.0)<1e-9);
    CHECK(std::fabs(pppplotgeom::bearing_deg(1,1)-45.0)<1e-9);
    CHECK(std::fabs(pppplotgeom::bearing_deg(-0.5,0.9)-330.9454)<0.001);
    //(outside the half width, either axis)
    CHECK(!pppplotgeom::off_plot(0.02,0.02,0.03));
    CHECK(!pppplotgeom::off_plot(0.03,0.03,0.03));
    CHECK(pppplotgeom::off_plot(0.031,0,0.03));
    CHECK(pppplotgeom::off_plot(0,-0.031,0.03));
    //(a reference within reach is in the plot with room (a quarter of its
    //larger coordinate at least): the user's, 4 cm away, on a 2 mm
    //solution's +-2 cm plot was only an arrow at the edge)
    const double se=0.0021,sn=0.0019;
    CHECK(pppplotgeom::off_plot(-0.0285,0.0281,pppplotgeom::plan_scale(se,sn).half));
    s=pppplotgeom::plan_scale(se,sn,-0.0285,0.0281);
    CHECK(!pppplotgeom::off_plot(-0.0285,0.0281,s.half));
    CHECK(0.0285*1.25<=s.half+1e-12);
    CHECK(std::fabs(s.half-0.04)<1e-9);
    CHECK(std::fabs(s.step-0.02)<1e-9);
    //(one already well inside the ellipse's plot: the same plot)
    s=pppplotgeom::plan_scale(se,sn,0.005,-0.004);
    CHECK(std::fabs(s.half-pppplotgeom::plan_scale(se,sn).half)<1e-12);
    CHECK(std::fabs(s.step-pppplotgeom::plan_scale(se,sn).step)<1e-12);
    //(one at the very edge of it: grown, so its marker and name aren't cut)
    s=pppplotgeom::plan_scale(se,sn,0.0195,0);
    CHECK(0.0195*1.25<=s.half+1e-12);
    //(up to 2 m: still in, on a coarser grid)
    CHECK(pppplotgeom::ref_in_reach(2.0,0.0)&&pppplotgeom::ref_in_reach(0.0,-2.0));
    CHECK(!pppplotgeom::off_plot(0.0,-2.0,pppplotgeom::plan_scale(se,sn,0.0,-2.0).half));
    for(const double d:{0.04,0.3,1.0,1.99})
    {
        const double e=d*std::sin(1.1),n=d*std::cos(1.1);
        s=pppplotgeom::plan_scale(se,sn,e,n);
        CHECK(pppplotgeom::ref_in_reach(e,n));
        CHECK(!pppplotgeom::off_plot(e,n,s.half));
        CHECK(1.25*std::max(std::fabs(e),std::fabs(n))<=s.half+1e-12);
        //(about three grid steps a side, not a crowd of lines)
        CHECK((s.half/s.step>=2.0-1e-9)&&(s.half/s.step<=6.0+1e-9));
    }
    //(beyond 2 m: the ellipse's plot, and the arrow at its edge)
    s=pppplotgeom::plan_scale(se,sn,2.1,0.3);
    CHECK(!pppplotgeom::ref_in_reach(2.1,0.3));
    CHECK(std::fabs(s.half-pppplotgeom::plan_scale(se,sn).half)<1e-12);
    CHECK(pppplotgeom::off_plot(2.1,0.3,s.half));
    //(a reference that isn't a number: the ellipse's plot)
    s=pppplotgeom::plan_scale(se,sn,qQNaN(),0.01);
    CHECK(std::fabs(s.half-pppplotgeom::plan_scale(se,sn).half)<1e-12);
}

static void test_wording()
{
    //(the set tags in plain words)
    CHECK(pppjob::set_plain_name("wum-nrt")=="Wuhan preliminary");
    CHECK(pppjob::set_plain_name("wum-rap")=="Wuhan rapid");
    CHECK(pppjob::set_plain_name("wum-fin")=="Wuhan final");
    CHECK(pppjob::set_plain_name("igs-fin")=="IGS final");
    CHECK(pppjob::set_plain_name("igs-rap")=="IGS rapid");
    CHECK(pppjob::set_plain_name("igs-ult")=="IGS preliminary");
    CHECK(pppjob::set_plain_name("cod-fin")=="CODE final");
    CHECK(pppjob::set_plain_name("esa-fin")=="ESA final");
    CHECK(pppjob::set_plain_name("gfz-rap")=="GFZ rapid");
    CHECK(pppjob::set_plain_name("")=="(not said)");
    CHECK(pppjob::set_plain_name("odd")=="odd");
    //(a product's name says its run: YYYYDDDhhmm; 5 Dec of 2026 is day 339)
    CHECK(pppjob::product_run_phrase("/c/2026/339/WUM0MGXNRT_20263391400_02D_01D_ERP.ERP")
          =="the 5 Dec 14:00 UTC run");
    CHECK(pppjob::product_run_phrase("WUM0MGXNRT_20263390000_02D_01D_ERP.ERP")
          =="the 5 Dec 00:00 UTC run");
    CHECK(pppjob::product_run_phrase("notes.txt").isEmpty());
    CHECK(pppjob::product_run_phrase("").isEmpty());
    //(the set and the run in one label; a final's daily 0000 file has no
    //run phrase, a near-real-time set's does)
    CHECK(pppjob::product_label("wum-nrt","WUM0MGXNRT_20263391400_02D_01D_ERP.ERP")
          =="Wuhan preliminary, the 5 Dec 14:00 UTC run");
    CHECK(pppjob::product_label("wum-nrt","WUM0MGXNRT_20263390000_02D_01D_ERP.ERP")
          =="Wuhan preliminary, the 5 Dec 00:00 UTC run");
    CHECK(pppjob::product_label("wum-fin","WUM0MGXFIN_20263390000_03D_01D_ERP.ERP")
          =="Wuhan final");
    CHECK(pppjob::product_label("igs-fin","IGS0OPSFIN_20263390000_01D_15M_ORB.SP3")
          =="IGS final");
    CHECK(pppjob::product_label("cod-fin","COD0MGXFIN_20263390000_01D_05M_ORB.SP3")
          =="CODE final");
    //(a daily rapid file's 0000 is not a run name; the ultra-rapid's is)
    CHECK(pppjob::product_label("wum-rap","WUM0MGXRAP_20263390000_01D_05M_ORB.SP3")
          =="Wuhan rapid");
    CHECK(pppjob::product_label("igs-rap","IGS0OPSRAP_20263390000_01D_15M_ORB.SP3")
          =="IGS rapid");
    CHECK(pppjob::product_label("igs-ult","IGS0OPSULT_20263390000_02D_15M_ORB.SP3")
          =="IGS preliminary, the 5 Dec 00:00 UTC run");
    //(no run in the @step, or no file: the set's name only)
    CHECK(pppjob::product_label("wum-nrt","")=="Wuhan preliminary");
    CHECK(pppjob::product_label("","")=="(not said)");
    //(what a run covers, UTC (the user, 9 Dec 2026: a 5 Dec run as 6 Dec's
    //result read as a mismatch): observed for 24 h from its start; a daily
    //set's file says nothing)
    CHECK(pppjob::product_run_cover("wum-nrt","WUM0MGXNRT_20263391400_02D_01D_ERP.ERP")=="observed until 6 Dec 14:00 UTC");
    CHECK(pppjob::product_label_cover("wum-nrt","WUM0MGXNRT_20263391400_02D_01D_ERP.ERP")
          =="Wuhan preliminary, the 5 Dec 14:00 UTC run (observed until 6 Dec 14:00 UTC)");
    CHECK(pppjob::product_label_cover("igs-ult","IGS0OPSULT_20263390000_02D_15M_ORB.SP3")
          =="IGS preliminary, the 5 Dec 00:00 UTC run (observed until 6 Dec 00:00 UTC)");
    CHECK(pppjob::product_run_cover("wum-fin","WUM0MGXFIN_20263390000_03D_01D_ERP.ERP").isEmpty());
    CHECK(pppjob::product_label_cover("wum-fin","WUM0MGXFIN_20263390000_03D_01D_ERP.ERP")=="Wuhan final");
    CHECK(pppjob::product_run_cover("wum-nrt","").isEmpty());
    {
        //(the tooltip: why a 5 Dec run is a result for 6 Dec)
        const QString t=pppjob::product_run_tip("wum-nrt","WUM0MGXNRT_20263391400_02D_01D_ERP.ERP",QDate(2026,12,6));
        //(its times on the run's GPS hour, as it's named, said so (9 Dec 2026))
        CHECK(t.contains("named by when it starts: this one 5 Dec 2026 14:00 UTC")&&
              t.contains("until 6 Dec 2026 14:00 UTC")&&
              t.contains("for 6 Dec 2026 UTC it covers the data up to 14:00 UTC")&&
              t.contains("Product times are GPS time, 18 s ahead of UTC")&&t.contains("13:59:42 UTC"));
        CHECK(pppjob::product_run_tip("wum-nrt","WUM0MGXNRT_20263390000_02D_01D_ERP.ERP",QDate(2026,12,5))
              .contains("observes all of 5 Dec 2026 UTC"));
        CHECK(pppjob::product_run_tip("wum-fin","WUM0MGXFIN_20263390000_03D_01D_ERP.ERP",QDate(2026,12,5)).isEmpty());
    }
    //(a day as the PPP tab names it: UTC's day, with the GPS day's number)
    CHECK(pppjob::day_name(QDate(2026,12,6))=="Sun 6 Dec 2026 UTC (GPS day 340)");
    CHECK(pppjob::day_short(QDate(2026,12,6))=="6 Dec 2026 UTC");
    CHECK(pppjob::day_short(QDate(2026,12,6),false)=="6 Dec UTC");
    CHECK(pppjob::day_short(QDate(2026,12,6),false,true)=="Sun 6 Dec UTC");
    CHECK(pppjob::day_name(QDate()).isEmpty());
    CHECK(pppjob::day_tip().contains("GPS days")&&pppjob::day_tip().contains("UTC"));
    //(a result's data: its hours and their span in true UTC, the epochs'
    //GPS time (as gnss_ppp writes them) less 18 leap seconds: 08:17:00 GPS
    //is 08:16:42 UTC. Until 9 Dec 2026 afternoon the GPS time said as UTC,
    //"08:17–18:41 UTC")
    {
        pppjob::DayResult d;
        d.hours=10.4;
        d.result.first_epoch=QDateTime(QDate(2026,12,6),QTime(8,17),QTimeZone::utc());
        d.result.last_epoch=QDateTime(QDate(2026,12,6),QTime(18,41),QTimeZone::utc());
        d.predicted=0;
        std::printf("the data's span, epochs 08:17-18:41 GPS time: \"%s\"\n",qPrintable(pppjob::day_result_data(d).section(QString::fromUtf8(" · "),0,0)));
        CHECK(pppjob::day_result_data(d).startsWith(QString::fromUtf8("10.4 h used, 08:16–18:40 UTC · none on predicted products")));
        CHECK(pppjob::data_utc(QDateTime(QDate(2026,12,6),QTime(0,0),QTimeZone::utc()))
              ==QDateTime(QDate(2026,12,5),QTime(23,59,42),QTimeZone::utc()));
        CHECK(!pppjob::data_utc(QDateTime()).isValid());
        //(the exact span, for the tooltip)
        const QString part_tip=pppjob::data_span_tip(d.result.first_epoch,d.result.last_epoch);
        CHECK(part_tip.contains("its first epoch 6 Dec 2026 08:16:42 UTC, its last 6 Dec 2026 18:40:42 UTC"));
        //(a GPS day's whole span: 00:00:00 to 23:59:30 GPS time is 23:59:42
        //the day before to 23:59:12 UTC: across a midnight, both ends
        //dated, cut to the minute alike so it reads 24 h (until the
        //coordinator's look of 9 Dec 2026, "23:59–23:59 UTC"))
        d.hours=24.0;
        d.result.first_epoch=QDateTime(QDate(2026,12,6),QTime(0,0),QTimeZone::utc());
        d.result.last_epoch=QDateTime(QDate(2026,12,6),QTime(23,59,30),QTimeZone::utc());
        std::printf("the data's span, a whole GPS day 00:00:00-23:59:30 GPS time: \"%s\"\n",qPrintable(pppjob::day_result_data(d).section(QString::fromUtf8(" · "),0,0)));
        CHECK(pppjob::day_result_data(d).startsWith(QString::fromUtf8("24.0 h used, 5 Dec 23:59 – 6 Dec 23:59 UTC · ")));
        const QString whole_tip=pppjob::data_span_tip(d.result.first_epoch,d.result.last_epoch);
        std::printf("  its tooltip: %s\n",qPrintable(whole_tip));
        CHECK(whole_tip.contains("its first epoch 5 Dec 2026 23:59:42 UTC, its last 6 Dec 2026 23:59:12 UTC"));
        CHECK(pppjob::data_span_tip(QDateTime(),d.result.last_epoch).isEmpty());
    }
    //(one unit, metres, signs on all)
    CHECK(pppjob::signed_metres(9.834483,2)=="+9.83 m");
    CHECK(pppjob::signed_metres(-14.701775,2)=="-14.70 m");
    CHECK(pppjob::signed_metres(0,3)=="+0.000 m");
    CHECK(pppjob::signed_metres(-1e-9,3)=="+0.000 m");
    CHECK(pppjob::signed_metres(qQNaN(),2).isEmpty());
    CHECK(pppjob::reference_offsets_text(-0.5,0.9,0.0)
          =="E -0.500 m, N +0.900 m, U +0.000 m");
    CHECK(pppjob::reference_offsets_text(-0.5,0.9,qQNaN())
          =="E -0.500 m, N +0.900 m (no ellipsoidal height: up not compared)");
    //(the inter-system biases, as the receiver clock offsets)
    CHECK(pppjob::inter_system_biases_text(9.834483,-14.701775)
          =="Receiver clock offsets from GPS (inter-system biases): Galileo +9.83 m, BeiDou -14.70 m");
    CHECK(pppjob::inter_system_biases_text(qQNaN(),-14.701775)
          =="Receiver clock offsets from GPS (inter-system biases): BeiDou -14.70 m");
    CHECK(pppjob::inter_system_biases_text(qQNaN(),qQNaN()).isEmpty());
    //(the NZGD2000 column beside "ITRF2020, 6 Dec 2026 13:28 UTC": no
    //epoch, and the line saying why, with the time it was converted from)
    CHECK(pppjob::nzgd2000_heading()=="NZGD2000, no epoch");
    CHECK(pppjob::nzgd2000_note("6 Dec 2026 13:28 UTC")==
          "NZGD2000 coordinates don't move with time (reference epoch 2000.0), so they have no date: they were "
          "converted from the 6 Dec 2026 13:28 UTC position by LINZ's deformation model.");
    CHECK(pppjob::nzgd2000_note("6 Dec 2026").contains("from the 6 Dec 2026 position"));
    CHECK(pppjob::nzgd2000_note(QString()).contains("from the day's position"));
}

static void test_result()
{
    pppjob::Result r;
    QString err;
    CHECK(pppjob::parse_result(full_result,r,err));
    if(!err.isEmpty())std::fprintf(stderr,"  (%s)\n",qPrintable(err));
    CHECK(std::fabs(r.xyz[0]-(-4771234.5678))<1e-6);
    CHECK(std::fabs(r.sigma_enu[2]-0.0054)<1e-12);
    CHECK(r.date==QDate(2026,12,6));
    CHECK(r.station=="GNSS");
    CHECK(r.n_epochs==2876);
    CHECK(r.n_arcs==40&&r.n_arcs_used==32);
    CHECK(r.n_rejected==7);
    CHECK(r.iterations==3);
    CHECK(std::fabs(r.sigma0-1.030878)<1e-9);
    CHECK(r.set=="wum-fin");
    CHECK(r.frame=="arp");
    CHECK(r.have_systems&&r.systems.value("G")==9&&r.systems.value("C")==16);
    CHECK((r.systems_present==QStringList{"gps","gal","bds"}));
    CHECK(std::fabs(r.isb_galileo-9.834483)<1e-9);
    CHECK(std::fabs(r.isb_beidou-(-14.701775))<1e-9);
    CHECK(r.sp3.endsWith("_ORB.SP3")&&r.clk.endsWith("_CLK.CLK")&&r.erp.endsWith("_ERP.ERP"));
    //(extra.systems as an object with counts is read when extra.system is absent)
    pppjob::Result o;
    CHECK(pppjob::parse_result("{\"solution\":{\"xyz\":[1,2,3],\"sigma_enu\":[0,0,0]},"
                               "\"extra\":{\"systems\":{\"G\":{\"n\":9},\"E\":{\"count\":7}}}}",o,err));
    CHECK(o.have_systems&&o.systems.value("G")==9&&o.systems.value("E")==7);
    CHECK(o.system_observations.isEmpty());
    //(the new extra.system shape: each system's satellites and observations)
    pppjob::Result n;
    CHECK(pppjob::parse_result("{\"solution\":{\"xyz\":[1,2,3],\"sigma_enu\":[0,0,0]},"
                               "\"extra\":{\"system\":{"
                               "\"G\":{\"satellites\":9,\"observations\":7610},"
                               "\"E\":{\"satellites\":7,\"observations\":5920},"
                               "\"C\":{\"satellites\":16,\"observations\":13500}}}}",n,err));
    CHECK(n.have_systems);
    CHECK(n.systems.value("G")==9&&n.systems.value("E")==7&&n.systems.value("C")==16);
    CHECK(n.system_observations.value("G")==7610);
    CHECK(n.system_observations.value("E")==5920);
    CHECK(n.system_observations.value("C")==13500);
    //(what a run that doesn't count them says: just the solution)
    pppjob::Result m;
    CHECK(pppjob::parse_result("{\"solution\":{\"xyz\":[1,2,3],\"sigma_enu\":[0,0,0]}}",m,err));
    CHECK(!m.have_systems&&m.systems.isEmpty());
    CHECK(m.systems_present.isEmpty());
    CHECK(!m.date.isValid()&&m.n_epochs==0);
    //(nor what it went without: an ERP and code biases not said aren't
    //missing ones)
    CHECK(!m.erp_said&&!m.bia_said&&m.degraded.isEmpty());
    CHECK(!std::isfinite(m.sigma_scale)&&!std::isfinite(m.sigma_formal_enu[0]));
    CHECK(!m.first_epoch.isValid()&&!m.last_epoch.isValid());
    //(what a run went without, the sigmas' scale and the data's span, as
    //gnss_ppp writes them since ppp-fixes and ppp-ar-2)
    pppjob::Result d;
    CHECK(pppjob::parse_result("{\"solution\":{\"xyz\":[1,2,3],\"sigma_enu\":[0.002,0.003,0.006],\"sigma_scale\":9.0,"
                               "\"sigma_formal_enu\":[0.0007,0.001,0.002]},"
                               "\"extra\":{\"erp\":\"\",\"bia\":\"\",\"degraded\":[\"no antenna file\",\"no GPT3 grid\"],"
                               "\"first_epoch\":\"2026-12-06T00:00:00\",\"last_epoch\":\"2026-12-06T18:41:00\"}}",d,err));
    CHECK(d.erp_said&&d.bia_said&&d.erp.isEmpty()&&d.bia.isEmpty());
    CHECK((d.degraded==QStringList{"no antenna file","no GPT3 grid"}));
    CHECK(std::fabs(d.sigma_scale-9.0)<1e-12);
    CHECK(std::fabs(d.sigma_formal_enu[1]-0.001)<1e-12);
    CHECK(d.first_epoch==QDateTime(QDate(2026,12,6),QTime(0,0),QTimeZone::utc()));
    CHECK(d.last_epoch==QDateTime(QDate(2026,12,6),QTime(18,41),QTimeZone::utc()));
    //(no solution at all: said)
    pppjob::Result bad;
    CHECK(!pppjob::parse_result("{\"solution\":{\"xyz\":[1,2]}}",bad,err));
    CHECK(!err.isEmpty());
    CHECK(!pppjob::parse_result("not json",bad,err));
}

static void test_day_status()
{
    QTemporaryDir tmp;
    CHECK(tmp.isValid());
    if(!tmp.isValid())return;
    const QString out=QDir(tmp.path()).filePath("results");
    CHECK(QDir().mkpath(out));
    const QDate day(2026,12,6);
    CHECK(pppjob::result_file(out,day)==QDir(out).filePath("RESULT_2026340.json"));
    //(no file: not yet)
    pppjob::DayStatus s=pppjob::day_status(out,day);
    CHECK(s.state==pppjob::DayState::NotYet);
    CHECK(s.path==QDir(out).filePath("RESULT_2026340.json"));
    //(a result: processed, with when and the run's own data)
    {
        QFile f(s.path);
        CHECK(f.open(QIODevice::WriteOnly));
        f.write(full_result);
    }
    s=pppjob::day_status(out,day);
    CHECK(s.state==pppjob::DayState::Processed);
    CHECK(s.when.isValid());
    CHECK(s.result.station=="GNSS"&&s.result.n_epochs==2876);
    CHECK(s.error.isEmpty());
    //(a file that isn't a result: failed, and why)
    {
        QFile f(QDir(out).filePath("RESULT_2026341.json"));
        CHECK(f.open(QIODevice::WriteOnly));
        f.write("{}");
    }
    s=pppjob::day_status(out,QDate(2026,12,7));
    CHECK(s.state==pppjob::DayState::Failed);
    CHECK(!s.error.isEmpty());
    //(a day that isn't a day: no file, no state)
    s=pppjob::day_status(out,QDate());
    CHECK(s.state==pppjob::DayState::NotYet);
}

static void test_steps()
{
    pppjob::Step s;
    CHECK(pppjob::parse_step("@step kind=SP3 state=busy retry=30",s));
    CHECK(s.kind=="SP3"&&s.state=="busy"&&s.retry==30);
    CHECK(pppjob::parse_step("@step kind=tier state=ok set=wum-nrt run=WUM0MGXNRT_20263391400_02D_01D_ERP.ERP",s));
    CHECK(s.kind=="tier"&&s.state=="ok"&&s.set=="wum-nrt");
    CHECK(s.run=="WUM0MGXNRT_20263391400_02D_01D_ERP.ERP");
    CHECK(pppjob::product_label(s.set,s.run)=="Wuhan preliminary, the 5 Dec 14:00 UTC run");
    CHECK(pppjob::parse_step("@step kind=read state=ok epochs=2876",s));
    CHECK(s.state=="ok"&&s.epochs==2876);
    CHECK(pppjob::parse_step("@step kind=solve state=ok sigma0=1.030878 iterations=3",s));
    CHECK(s.state=="ok"&&std::fabs(s.sigma0-1.030878)<1e-9&&s.iterations==3);
    CHECK(pppjob::parse_step("@step kind=write state=ok path=/tmp/cache/results/RESULT_2026340.json",s));
    CHECK(s.path.endsWith("RESULT_2026340.json"));
    //(a path with spaces, as gnss_ppp %-encodes it: one word, decoded)
    CHECK(pppjob::parse_step("@step kind=write state=ok path=C:/Users/Ann%20Smith/OneDrive%20-%20Org/gnss%20products"
                             "/results/RESULT_2026340.json",s));
    CHECK(s.path=="C:/Users/Ann Smith/OneDrive - Org/gnss products/results/RESULT_2026340.json");
    CHECK(QFileInfo(s.path).fileName()=="RESULT_2026340.json");
    CHECK(pppjob::parse_step("@step kind=atx state=cached",s));
    CHECK(s.state=="cached"&&s.retry==-1);
    CHECK(pppjob::parse_step("@step kind=ERP state=missing",s));
    //(a better set whose servers didn't answer: said, in the run's step and
    //in the look for better products (29 Dec 2026))
    CHECK(pppjob::parse_step("@step kind=tier state=ok set=wum-rap run=WUM0MGXRAP_20263400000_01D_05M_ORB.SP3 unreachable=cod-fin",s));
    CHECK(s.unreachable=="cod-fin");
    CHECK(pppjob::tier_step_text(s.set,s.run,s.upgraded,s.notout,s.due,s.incomplete,s.missing,s.unreachable)
          .contains("CODE final: its servers couldn't be reached, asked again later"));
    {
        pppjob::CheckAnswer a;
        CHECK(pppjob::parse_check("@check set=wum-rap run=WUM0MGXRAP_20263400000_01D_05M_ORB.SP3 unreachable=cod-fin",a));
        CHECK(a.available&&(a.set=="wum-rap")&&(a.unreachable=="cod-fin"));
        CHECK(pppjob::parse_check("@check state=none unreachable=cod-fin",a));
        CHECK(!a.available&&(a.unreachable=="cod-fin"));
        CHECK(pppjob::parse_check("@check state=none",a)&&a.unreachable.isEmpty());
    }
    //(the sets by kind alone; CODE's final before Wuhan's, and a day's CODE
    //result its best over a Wuhan final with more data)
    CHECK((pppjob::set_tier_name("cod-fin")=="Final")&&(pppjob::set_tier_name("wum-fin")=="Final")&&
          (pppjob::set_tier_name("gfz-rap")=="Rapid")&&(pppjob::set_tier_name("wum-nrt")=="Preliminary"));
    CHECK(pppjob::centre_order(pppjob::first_final)<pppjob::centre_order("wum-fin"));
    CHECK(pppjob::centre_order("wum-fin")<pppjob::centre_order("igs-fin"));
    {
        pppjob::DayResult c,w;
        c.tier=w.tier=pppjob::Tier::Final;
        c.result.set="cod-fin";
        w.result.set="wum-fin";
        c.hours=23.0;
        w.hours=24.0;
        CHECK(pppjob::result_ranks_above(c,w)&&!pppjob::result_ranks_above(w,c));
        //(not one on too little data, nor a rapid over a final)
        c.hours=0.2;
        CHECK(!pppjob::result_ranks_above(c,w));
        c.hours=23.0;
        c.tier=pppjob::Tier::Rapid;
        CHECK(!pppjob::result_ranks_above(c,w));
    }
    //(CAS's signal delays: the day's own file, else one up to 21 days older)
    {
        QTemporaryDir td;
        const QString dir=td.path()+"/2026/340";
        CHECK(QDir().mkpath(dir));
        QFile f(dir+"/CAS0OPSRAP_20263400000_01D_01D_DCB.BIA");
        CHECK(f.open(QIODevice::WriteOnly)&&(f.write("%=BIA")==5));
        f.close();
        const QDate d=QDate(2026,1,1).addDays(339);
        CHECK(pppjob::cached_dcb(td.path(),d)&&pppjob::cached_dcb(td.path(),d.addDays(21)));
        CHECK(!pppjob::cached_dcb(td.path(),d.addDays(22))&&!pppjob::cached_dcb(td.path(),d.addDays(-1)));
    }
    //(a re-process names the tier it replaced)
    CHECK(pppjob::parse_step("@step kind=tier state=ok set=wum-rap "
                             "run=WUM0MGXRAP_20263400000_01D_05M_ORB.SP3 upgraded=wum-nrt",s));
    CHECK(s.kind=="tier"&&s.state=="ok"&&s.set=="wum-rap"&&s.upgraded=="wum-nrt");
    CHECK(pppjob::tier_step_text(s.set,s.run,s.upgraded)
          =="rapid now out: downloaded (replaces preliminary)");
    CHECK(pppjob::tier_step_text("wum-fin","WUM0MGXFIN_20263400000_01D_01D_ERP.ERP","wum-rap")
          =="final now out: downloaded (replaces rapid)");
    CHECK(pppjob::tier_step_text("wum-fin","WUM0MGXFIN_20263400000_01D_01D_ERP.ERP","wum-nrt")
          =="final now out: downloaded (replaces preliminary)");
    //(the same set: a newer run of it, its time from the run's name)
    CHECK(pppjob::tier_step_text("wum-nrt","WUM0MGXNRT_20263391900_02D_01D_ERP.ERP","wum-nrt")
          =="a newer preliminary run (5 Dec 19:00 UTC) downloaded");
    //(the better tier the run passed over: not out yet with its usual day,
    //or not complete yet)
    CHECK(pppjob::parse_step("@step kind=tier state=ok set=wum-nrt run=WUM0MGXNRT_20263391900_02D_01D_ERP.ERP "
                             "upgraded=wum-nrt notout=wum-rap due=2026-12-09",s));
    CHECK(s.notout=="wum-rap"&&s.due=="2026-12-09"&&!s.incomplete);
    CHECK(pppjob::tier_step_text(s.set,s.run,s.upgraded,s.notout,s.due,s.incomplete)
          =="a newer preliminary run (5 Dec 19:00 UTC) downloaded; rapid not out yet (due about 9 Dec UTC)");
    CHECK(pppjob::parse_step("@step kind=tier state=ok set=wum-nrt run=WUM0MGXNRT_20263391900_02D_01D_ERP.ERP "
                             "incomplete=wum-rap",s));
    CHECK(s.notout=="wum-rap"&&s.incomplete&&s.due.isEmpty());
    CHECK(pppjob::tier_step_text(s.set,s.run,s.upgraded,s.notout,s.due,s.incomplete)
          =="Wuhan preliminary, the 5 Dec 19:00 UTC run; rapid not complete yet");
    //(10 Dec 2026, the user: "it says rapid now out but products near real
    //time": the step says which of the set's files aren't out)
    CHECK(pppjob::parse_step("@step kind=tier state=ok set=wum-nrt run=WUM0MGXNRT_20263391900_02D_01D_ERP.ERP "
                             "incomplete=wum-rap missing=CLK",s));
    CHECK(s.incomplete&&(s.missing==QStringList{"CLK"}));
    CHECK(pppjob::tier_step_text(s.set,s.run,s.upgraded,s.notout,s.due,s.incomplete,s.missing)
          =="Wuhan preliminary, the 5 Dec 19:00 UTC run; rapid not complete yet: its clocks (CLK) aren't "
            "out yet; it's used once they are");
    CHECK(pppjob::tier_step_text("wum-nrt","WUM0MGXNRT_20263391900_02D_01D_ERP.ERP",QString(),"wum-rap",QString(),
                                 true,{"SP3","CLK","BIA"})
          =="Wuhan preliminary, the 5 Dec 19:00 UTC run; rapid not complete yet: its orbits (SP3), clocks "
            "(CLK) and code biases (BIA) aren't out yet; it's used once they are");
    CHECK(pppjob::missing_words({"SP3","CLK"})=="orbits and clocks");
    CHECK(pppjob::missing_words({"BIA"},true)=="code biases (BIA)");
    CHECK(pppjob::tier_step_text("wum-rap","WUM0MGXRAP_20263400000_01D_01D_ERP.ERP",QString(),"wum-fin","2026-12-20")
          =="Wuhan rapid; final not out yet (due about 20 Dec UTC)");
    //(no upgrade: the products in plain words)
    CHECK(pppjob::tier_step_text("wum-nrt","WUM0MGXNRT_20263391900_02D_01D_ERP.ERP",QString())
          =="Wuhan preliminary, the 5 Dec 19:00 UTC run");
    CHECK(pppjob::tier_step_text("wum-fin","WUM0MGXFIN_20263390000_03D_01D_ERP.ERP",QString())
          =="Wuhan final");
    //(the inputs' step (9 Dec 2026): a result kept, nothing having changed,
    //its file and time; or why the run computes)
    CHECK(pppjob::parse_step("@step kind=inputs state=ok unchanged=1 path=/c/results/RESULT_2026342.json "
                             "when=2026-12-08T21:04:33Z hash=e98d7c9916b43d10 note=nothing%20has%20changed",s));
    CHECK((s.kind=="inputs")&&(s.unchanged==1)&&(s.path=="/c/results/RESULT_2026342.json")&&
          (s.when==QDateTime(QDate(2026,12,8),QTime(21,4,33),QTimeZone::utc()))&&(s.hash=="e98d7c9916b43d10")&&
          (s.note=="nothing has changed"));
    CHECK(pppjob::parse_step("@step kind=inputs state=ok unchanged=0 note=the%20observations%20have%20grown",s));
    CHECK((s.unchanged==0)&&!s.when.isValid()&&(s.note=="the observations have grown"));
    CHECK(pppjob::parse_step("@step kind=read state=ok epochs=5",s)&&(s.unchanged==-1));
    //(the background check's one machine line)
    pppjob::CheckAnswer a;
    CHECK(pppjob::parse_check("@check set=wum-rap run=WUM0MGXRAP_20263391600_01D_05M_ORB.SP3",a));
    CHECK(a.available&&a.set=="wum-rap"&&a.run=="WUM0MGXRAP_20263391600_01D_05M_ORB.SP3");
    CHECK(pppjob::parse_check("@check state=none",a));
    CHECK(!a.available&&a.set.isEmpty()&&a.run.isEmpty());
    CHECK(a.partial.isEmpty()&&a.missing.isEmpty()&&!a.checked.isValid());
    //(a better tier partly out: its tag, the kinds not out, the look's time)
    CHECK(pppjob::parse_check("@check set=wum-nrt run=WUM0MGXNRT_20263420000_02D_01D_ERP.ERP partial=wum-rap "
                              "missing=CLK,BIA checked=2026-12-10T07:05:00Z",a));
    CHECK(a.available&&(a.set=="wum-nrt")&&(a.partial=="wum-rap")&&(a.missing==QStringList{"CLK","BIA"})&&
          (a.checked==QDateTime(QDate(2026,12,10),QTime(7,5),QTimeZone::utc())));
    CHECK(pppjob::parse_check("@check state=none partial=wum-rap missing=SP3",a));
    CHECK(!a.available&&(a.partial=="wum-rap")&&(a.missing==QStringList{"SP3"})&&!a.checked.isValid());
    //(not check lines, an unknown state, a set without the line's shape)
    CHECK(!pppjob::parse_check("@step kind=tier state=ok set=wum-fin",a));
    CHECK(!pppjob::parse_check("@check state=busy",a));
    CHECK(!pppjob::parse_check("check set=wum-fin run=x",a));
    CHECK(!pppjob::parse_check("",a));
    //(not a step line, no kind, no state, an unknown state)
    CHECK(!pppjob::parse_step("  SP3: cached WUM0MGX.SP3",s));
    CHECK(!pppjob::parse_step("@step state=ok",s));
    CHECK(!pppjob::parse_step("@step kind=SP3",s));
    CHECK(!pppjob::parse_step("@step kind=SP3 state=finished",s));
}

static void test_sources()
{
    const QVector<pppjob::SourceRule> defs=pppjob::default_sources();
    CHECK(defs.size()>30);
    CHECK(!defs.isEmpty()&&defs.front().kind=="SP3"&&defs.front().set=="wum-fin");
    bool have_atx=false;
    for(const pppjob::SourceRule &r:defs)have_atx=have_atx||((r.kind=="ATX")&&(r.set=="any"));
    CHECK(have_atx);
    //(written and read back: the same list)
    QString err;
    QVector<pppjob::SourceRule> back=pppjob::parse_sources(pppjob::sources_text(defs),err);
    CHECK(err.isEmpty());
    CHECK(back.size()==defs.size());
    if(back.size()==defs.size())
        for(int i=0;i<defs.size();i++)
        {
            CHECK(back[i].kind==defs[i].kind);
            CHECK(back[i].set==defs[i].set);
            CHECK(back[i].tmpl==defs[i].tmpl);
        }
    //(comments and blank lines are skipped; a local path is a template too)
    const QByteArray text=
        "# gnss_ppp's sources\n"
        "\n"
        "SP3 wum-fin https://example.org/{week}/{file}\n"
        "ATX any /mnt/archive/igs20.atx\n";
    back=pppjob::parse_sources(text,err);
    CHECK(err.isEmpty());
    CHECK(back.size()==2);
    CHECK(back.value(1).tmpl=="/mnt/archive/igs20.atx");
    //(no rules at all, and a URL with spaces: said; a folder of this
    //computer's may have them)
    CHECK(pppjob::parse_sources("# only comments\n",err).isEmpty());
    CHECK(!err.isEmpty());
    CHECK(pppjob::parse_sources("SP3 wum-fin https://example.org/two words\n",err).isEmpty());
    CHECK(!err.isEmpty());
    CHECK(pppjob::parse_sources("ATX any /mnt/my archive/igs20.atx\n",err).value(0).tmpl=="/mnt/my archive/igs20.atx");
    CHECK(err.isEmpty());
    //(the defaults are gnss_ppp's own: the same rules in its order, IGN's
    //mirror first for Wuhan's near-real-time set)
    const gnss::Sources lib_sources=gnss::Sources::defaults();
    const std::vector<gnss::SourceRule> &lib=lib_sources.rules();
    CHECK((size_t)defs.size()==lib.size());
    bool same=((size_t)defs.size()==lib.size());
    for(int i=0;same&&i<defs.size();i++)
        same=(defs[i].kind.toStdString()==lib[(size_t)i].kind)&&(defs[i].set.toStdString()==lib[(size_t)i].set)&&
             (defs[i].tmpl.toStdString()==lib[(size_t)i].tmpl);
    CHECK(same);
    QString first_nrt;
    for(const pppjob::SourceRule &r:defs)
        if((r.kind=="SP3")&&(r.set=="wum-nrt")){first_nrt=r.tmpl;break;}
    //(WUM's near-real-time runs SOPAC's HTTPS first since 11 Dec: the user's
    //network fails on FTP)
    CHECK(first_nrt.startsWith("https://garner.ucsd.edu/"));
    CHECK(!pppjob::retired_sources(defs));
    //(a cache's file that is exactly the retired list (Wuhan first, no IGN)
    //shows today's defaults; one rule edited, it is the user's and stays)
    QVector<pppjob::SourceRule> old;
    for(const gnss::SourceRule &x:gnss::Sources::retired_defaults_list())
        old.push_back({QString::fromStdString(x.kind),QString::fromStdString(x.set),QString::fromStdString(x.tmpl)});
    CHECK(pppjob::retired_sources(old));
    QTemporaryDir tmp;
    CHECK(tmp.isValid());
    if(!tmp.isValid())return;
    const QString cache=tmp.path();
    {
        QFile f(pppjob::sources_file(cache));
        CHECK(f.open(QIODevice::WriteOnly));
        f.write(pppjob::sources_text(old));
    }
    QString lerr;
    const QVector<pppjob::SourceRule> shown=pppjob::load_sources_file(cache,lerr);
    CHECK(shown.size()==defs.size()&&!shown.isEmpty()&&shown.front().tmpl==defs.front().tmpl);
    old[0].tmpl="ftp://my.mirror.example/{week}/{file}";
    CHECK(!pppjob::retired_sources(old));
    {
        QFile f(pppjob::sources_file(cache));
        CHECK(f.open(QIODevice::WriteOnly|QIODevice::Truncate));
        f.write(pppjob::sources_text(old));
    }
    const QVector<pppjob::SourceRule> kept=pppjob::load_sources_file(cache,lerr);
    //(kept as edited; the kinds added since (the datum files, the IGS
    //finals' BIA, LINZ's marks) shown after it, as gnss_ppp appends them)
    std::vector<gnss::SourceRule> ov;
    for(const pppjob::SourceRule &x:old)ov.push_back({x.kind.toStdString(),x.set.toStdString(),x.tmpl.toStdString()});
    const std::vector<gnss::SourceRule> added=gnss::Sources::missing_added(ov);
    CHECK(kept.size()==old.size()+(int)added.size()&&!kept.isEmpty()&&kept.front().tmpl=="ftp://my.mirror.example/{week}/{file}");
    bool marks_shown=false;
    for(int i=old.size();i<kept.size();i++)marks_shown=marks_shown||(kept[i].kind=="MARKS");
    CHECK(marks_shown);
    for(int i=0;(i<old.size())&&(i<kept.size());i++)CHECK(kept[i].kind==old[i].kind&&kept[i].tmpl==old[i].tmpl);
    //(a file as 11 Dec's builds wrote it, every group as built in: shown
    //with WUM's near-real-time runs SOPAC's HTTPS first, and GFZ's rapid
    //rules at its end, as gnss_ppp makes it on its next run)
    QVector<pppjob::SourceRule> d11;
    for(const pppjob::SourceRule &r:defs)
        if((r.set!="wum-nrt")&&(r.set!="gfz-rap"))d11.push_back(r);
    for(const gnss::SourceRule &x:gnss::Sources::defaults_20261211())
        d11.push_back({QString::fromStdString(x.kind),QString::fromStdString(x.set),QString::fromStdString(x.tmpl)});
    {
        QFile f(pppjob::sources_file(cache));
        CHECK(f.open(QIODevice::WriteOnly|QIODevice::Truncate));
        f.write(pppjob::sources_text(d11));
    }
    const QVector<pppjob::SourceRule> up=pppjob::load_sources_file(cache,lerr);
    QString up_nrt;
    int gfz=0;
    for(const pppjob::SourceRule &r:up)
    {
        if(up_nrt.isEmpty()&&(r.kind=="SP3")&&(r.set=="wum-nrt"))up_nrt=r.tmpl;
        gfz+=(r.set=="gfz-rap");
    }
    CHECK(up_nrt.startsWith("https://garner.ucsd.edu/"));
    //(four servers for each of its four files)
    CHECK(gfz==16);
    CHECK(up.size()==defs.size());
}

static void test_tiers()
{
    using pppjob::Tier;
    //(the tags' tiers: finals, rapid sets, near-real-time)
    CHECK(pppjob::set_tier("wum-fin")==Tier::Final);
    CHECK(pppjob::set_tier("igs-fin")==Tier::Final);
    CHECK(pppjob::set_tier("cod-fin")==Tier::Final);
    CHECK(pppjob::set_tier("esa-fin")==Tier::Final);
    CHECK(pppjob::set_tier("wum-rap")==Tier::Rapid);
    CHECK(pppjob::set_tier("gfz-rap")==Tier::Rapid);
    CHECK(pppjob::set_tier("igs-rap")==Tier::Rapid);
    CHECK(pppjob::set_tier("wum-nrt")==Tier::Nrt);
    CHECK(pppjob::set_tier("igs-ult")==Tier::Nrt);
    CHECK(pppjob::set_tier("auto")==Tier::None);
    CHECK(pppjob::set_tier("")==Tier::None);
    //(the order: finals > rapid > near-real-time)
    CHECK(pppjob::tier_is_better(Tier::Final,Tier::Rapid));
    CHECK(pppjob::tier_is_better(Tier::Final,Tier::Nrt));
    CHECK(pppjob::tier_is_better(Tier::Rapid,Tier::Nrt));
    CHECK(pppjob::tier_is_better(Tier::Nrt,Tier::None));
    CHECK(!pppjob::tier_is_better(Tier::Rapid,Tier::Final));
    CHECK(!pppjob::tier_is_better(Tier::Nrt,Tier::Rapid));
    CHECK(!pppjob::tier_is_better(Tier::None,Tier::Nrt));
    CHECK(!pppjob::tier_is_better(Tier::Final,Tier::Final));
    CHECK(pppjob::tier_word(Tier::Final)=="final");
    CHECK(pppjob::tier_word(Tier::Rapid)=="rapid");
    CHECK(pppjob::tier_word(Tier::Nrt)=="preliminary");
    CHECK(pppjob::tier_word(Tier::None).isEmpty());
    //(the Days list's "still due" line, from the observation day: the
    //automatic choice's first rapid, GFZ's, the next day (Wuhan's three days
    //on), IGS's (after its ultra-rapid) the next day, a final two weeks on)
    CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,6))
          =="rapid due about 7 Dec UTC; final due about 20 Dec UTC");
    CHECK(pppjob::day_outlook("igs-ult",QDate(2026,12,6))
          =="rapid due about 7 Dec UTC; final due about 20 Dec UTC");
    CHECK(pppjob::day_outlook("igs-rap",QDate(2026,12,6))
          =="final due about 20 Dec UTC");
    CHECK(pppjob::day_outlook("wum-rap",QDate(2026,12,30))
          =="final due about 13 Jan UTC");
    //(past its usual day: late, not still due (the user, 29 Dec 2026: "we are
    //well beyond the final date it said"); on the day itself and the next still "due
    //about")
    {
        const pppjob::PartlyOut none;
        CHECK(pppjob::day_outlook("gfz-rap",QDate(2026,12,9),Tier::None,false,none,QDate(2026,12,24))
              =="final due about 23 Dec UTC");
        CHECK(pppjob::day_outlook("gfz-rap",QDate(2026,12,9),Tier::None,false,none,QDate(2026,12,25))
              =="final late (usually out by 23 Dec UTC)");
        CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,9),Tier::None,false,none,QDate(2026,12,12))
              =="rapid late (usually out by 10 Dec UTC); final due about 23 Dec UTC");
        CHECK(pppjob::day_outlook("gfz-rap",QDate(2026,12,9),Tier::Final,false,none,QDate(2026,12,29))
              =="final now out");
    }
    //(what the background check found, in its place)
    CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,6),Tier::Rapid)
          =="rapid now out; final due about 20 Dec UTC");
    CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,6),Tier::Final)
          =="final now out");
    CHECK(pppjob::day_outlook("wum-rap",QDate(2026,12,6),Tier::Final)
          =="final now out");
    CHECK(pppjob::day_outlook("wum-rap",QDate(2026,12,6),Tier::Rapid)
          =="final due about 20 Dec UTC");
    //(a better tier partly out (its marker, not all of its set): said so in
    //its place, never "now out"; the look's time UTC, dated when it isn't
    //today's)
    {
        TimeShown::set_local_too(false);
        pppjob::PartlyOut p;
        p.tier=Tier::Rapid;
        p.missing={"CLK"};
        p.checked=QDateTime(QDateTime::currentDateTimeUtc().date().addDays(-3),QTime(7,5),QTimeZone::utc());
        CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,8),Tier::None,false,p)
              =="rapid partly out (its clocks not yet; checked "+p.checked.toString("d MMM")+
                " 07:05 UTC); final due about 22 Dec UTC");
        p.checked=QDateTime::currentDateTimeUtc();
        CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,8),Tier::None,false,p)
              =="rapid partly out (its clocks not yet; checked "+p.checked.toString("HH:mm")+
                " UTC); final due about 22 Dec UTC");
        p.missing={"SP3","CLK","BIA"};
        p.checked=QDateTime();
        CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,8),Tier::None,false,p)
              =="rapid partly out (its orbits, clocks and code biases not yet); final due about 22 Dec UTC");
        //(a whole tier found says itself; a partly out tier not better than
        //the result's is not said)
        CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,8),Tier::Rapid,false,p)
              =="rapid now out; final due about 22 Dec UTC");
        CHECK(pppjob::day_outlook("wum-rap",QDate(2026,12,8),Tier::None,false,p)
              =="final due about 22 Dec UTC");
        p.tier=Tier::Final;
        p.missing={"BIA"};
        CHECK(pppjob::day_outlook("wum-rap",QDate(2026,12,8),Tier::None,false,p)
              =="final partly out (its code biases not yet)");
        CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,8),Tier::Rapid,false,p)
              =="rapid now out; final partly out (its code biases not yet)");
    }
    CHECK(pppjob::day_outlook("wum-fin",QDate(2026,12,6)).isEmpty());
    CHECK(pppjob::day_outlook("cod-fin",QDate(2026,12,6)).isEmpty());
    CHECK(pppjob::day_outlook("odd",QDate(2026,12,6)).isEmpty());
    CHECK(pppjob::day_outlook("wum-nrt",QDate()).isEmpty());
    //(a better tier found for a day: the row's mark, only when it's better)
    CHECK(pppjob::upgrade_mark(Tier::None,Tier::Rapid)=="rapid now out");
    CHECK(pppjob::upgrade_mark(Tier::Nrt,Tier::Rapid)=="rapid now out");
    CHECK(pppjob::upgrade_mark(Tier::None,Tier::Final)=="final now out");
    CHECK(pppjob::upgrade_mark(Tier::Nrt,Tier::Final)=="final now out");
    CHECK(pppjob::upgrade_mark(Tier::Rapid,Tier::Final)=="final now out");
    CHECK(pppjob::upgrade_mark(Tier::Rapid,Tier::Rapid).isEmpty());
    CHECK(pppjob::upgrade_mark(Tier::Final,Tier::Final).isEmpty());
    CHECK(pppjob::upgrade_mark(Tier::Final,Tier::Rapid).isEmpty());
    CHECK(pppjob::upgrade_mark(Tier::None,Tier::Nrt).isEmpty());
    //(the near-real-time run observing all of the data, out: said once in
    //the outlook; a better tier found says itself instead)
    CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,6),Tier::None,true)
          =="fully observed run now out; rapid due about 7 Dec UTC; final due about 20 Dec UTC");
    CHECK(pppjob::day_outlook("wum-nrt",QDate(2026,12,6),Tier::Rapid,true)
          =="rapid now out; final due about 20 Dec UTC");
    CHECK(pppjob::day_outlook("wum-rap",QDate(2026,12,6),Tier::None,true)
          =="final due about 20 Dec UTC");
    //(a run observes its first 24 hours: the 5 Dec 14:00 run up to 6 Dec
    //14:00, so not data to 18:41; the 19:00 run does)
    const QDateTime end(QDate(2026,12,6),QTime(18,41),Qt::UTC);
    CHECK(pppjob::run_start("WUM0MGXNRT_20263391400_02D_05M_ORB.SP3")==QDateTime(QDate(2026,12,5),QTime(14,0),Qt::UTC));
    CHECK(!pppjob::run_observes("/c/2026/340/WUM0MGXNRT_20263391400_02D_05M_ORB.SP3",end));
    CHECK(pppjob::run_observes("WUM0MGXNRT_20263391900_02D_01D_ERP.ERP",end));
    CHECK(pppjob::run_observes("WUM0MGXNRT_20263391841_02D_01D_ERP.ERP",end));
    CHECK(!pppjob::run_observes("WUM0MGXNRT_20263391840_02D_01D_ERP.ERP",end));
    CHECK(!pppjob::run_observes("not a product",end));
    CHECK(!pppjob::run_observes("WUM0MGXNRT_20263391900_02D_01D_ERP.ERP",QDateTime()));
}

static void test_archived()
{
    QTemporaryDir tmp;
    CHECK(tmp.isValid());
    if(!tmp.isValid())return;
    const QString dir=tmp.path();
    auto make=[&](const QString &name)
    {
        QFile f(QDir(dir).filePath(name));
        if(!f.open(QIODevice::WriteOnly))return;
        f.write(full_result);
    };
    //(the best one and three superseded ones: the best is not listed)
    make("RESULT_2026340.json");
    make("RESULT_2026340_wum-nrt_20263391400.json");
    make("RESULT_2026340_wum-rap_20263400000.json");
    make("RESULT_2026340_wum-fin_20263401200.json");
    //(one whose file didn't say its products: listed last)
    make("RESULT_2026340_older_1.json");
    //(not this day's; a name that isn't an archive's; another day's)
    make("RESULT_2026339_wum-nrt_20263391400.json");
    make("RESULT_2026340_notes.json");
    make("RESULT_20263400_wum-nrt_20263391400.json");
    make("RESULT_2026339_older_1.json");
    const QDate day(2026,12,6);
    const QStringList got=pppjob::archived_results(dir,day);
    CHECK(got.size()==4);
    if(got.size()==4)
    {
        //(the newest run first: 20263401200, 20263400000, 20263391400; then
        //the one that doesn't say)
        CHECK(got[0].endsWith("RESULT_2026340_wum-fin_20263401200.json"));
        CHECK(got[1].endsWith("RESULT_2026340_wum-rap_20263400000.json"));
        CHECK(got[2].endsWith("RESULT_2026340_wum-nrt_20263391400.json"));
        CHECK(got[3].endsWith("RESULT_2026340_older_1.json"));
    }
    CHECK(pppjob::archived_result_label(got.value(3))=="an earlier result (its products not recorded)");
    CHECK(pppjob::archived_result_set(got.value(3)).isEmpty());
    //(the labels: the set and the run)
    CHECK(pppjob::archived_result_set(got.value(2))=="wum-nrt");
    CHECK(pppjob::archived_result_label(got.value(2))
          =="Wuhan preliminary, the 5 Dec 14:00 UTC run");
    CHECK(pppjob::archived_result_label(got.value(1))=="Wuhan rapid");
    CHECK(pppjob::archived_result_set(QDir(dir).filePath("RESULT_2026340.json")).isEmpty());
    CHECK(pppjob::archived_result_label(QDir(dir).filePath("RESULT_2026340_notes.json"))
          =="RESULT_2026340_notes.json");
    //(another day, and no day: nothing)
    CHECK(pppjob::archived_results(dir,QDate(2026,12,7)).isEmpty());
    CHECK(pppjob::archived_results(dir,QDate()).isEmpty());
    CHECK(pppjob::archived_results("",day).isEmpty());
}

//(P3 stage 2: the result's datums read, its epoch, the comparison in the
//reference's own datum, gnss_datum's command line and answers, the Datums
//page's settings, and the defaults asked of gnss_ppp itself)
static const char *const nz_result=
    "{\"solution\": {\"xyz\": [-4779860.9786, 437125.2533, -4186286.2229],"
    " \"sigma_enu\": [0.004, 0.002, 0.005], \"date\": \"2026-12-06\", \"station\": \"GNSS\"},"
    " \"extra\": {\"set\": \"wum-nrt\", \"frame\": \"arp\"},"
    " \"datums\": {\"epoch\": \"2026-12-06T09:20:15Z\", \"epoch_year\": 2026.930730,"
    " \"nzgd2000\": {\"lat\": -41.2849523000, \"lon\": 174.7747577000, \"h\": 48.5200,"
    " \"deformation_enu\": [-0.5000, 0.9000, 0.0000]},"
    " \"model\": {\"name\": \"NZGD2000 deformation model\", \"version\": \"20180701\","
    " \"release_date\": \"2018-07-01\", \"file\": \"nzgd2000_deformation_20180701_full.zip\"},"
    " \"nzvd2016\": {\"height\": 36.1200, \"geoid_height\": 12.4000},"
    " \"geoid\": {\"name\": \"NZGeoid2016\", \"grid\": \"New_Zealand_Quasigeoid_2016.sid\","
    " \"file\": \"nzgeoid2016_sid.zip\"}}}";

static void test_datums()
{
    //---- the result's datums
    pppjob::Result r;
    QString err;
    CHECK(pppjob::parse_result(nz_result,r,err));
    CHECK(r.have_datums&&r.have_nzgd2000);
    CHECK(r.epoch==QDateTime(QDate(2026,12,6),QTime(9,20,15),QTimeZone::utc()));
    CHECK(std::fabs(r.epoch_year-2026.930730)<1e-9);
    CHECK(std::fabs(r.nz_lat-(-41.2849523))<1e-12&&std::fabs(r.nz_lon-174.7747577)<1e-12&&std::fabs(r.nz_h-48.52)<1e-9);
    CHECK(std::fabs(r.nzvd2016-36.12)<1e-9&&std::fabs(r.geoid_height-12.40)<1e-9);
    CHECK(r.model_version=="20180701"&&r.model_release=="2018-07-01"&&r.geoid_name=="NZGeoid2016");
    CHECK(r.geoid_grid=="New_Zealand_Quasigeoid_2016.sid"&&r.datum_note.isEmpty());
    CHECK(pppjob::result_epoch(r)==r.epoch);
    //(a result from before: no datums, its day's noon; outside New Zealand:
    //the epoch and why there's no NZGD2000)
    pppjob::Result old;
    CHECK(pppjob::parse_result(full_result,old,err));
    CHECK(!old.have_datums&&!old.have_nzgd2000&&!old.epoch.isValid());
    CHECK(pppjob::result_epoch(old)==QDateTime(QDate(2026,12,6),QTime(12,0),QTimeZone::utc()));
    pppjob::Result away;
    CHECK(pppjob::parse_result("{\"solution\":{\"xyz\":[1,2,3],\"sigma_enu\":[0,0,0]},\"datums\":{\"epoch\":"
                               "\"2026-12-06T09:20:15Z\",\"note\":\"outside New Zealand's deformation model\"}}",away,err));
    CHECK(away.have_datums&&!away.have_nzgd2000&&away.epoch.isValid()&&away.datum_note.startsWith("outside"));
    CHECK(!std::isfinite(away.nzvd2016));
    CHECK(!pppjob::result_epoch(pppjob::Result()).isValid());
    //(LINZ's decimal years: 2 July 2024 at 00:00 is 2024.5 in a leap year)
    CHECK(std::fabs(pppjob::decimal_year(QDateTime(QDate(2024,7,2),QTime(0,0),QTimeZone::utc()))-2024.5)<1e-12);
    CHECK(!std::isfinite(pppjob::decimal_year(QDateTime())));

    //---- the comparison, in the reference's own datum
    auto near=[](double a,double b,double tol){return std::isfinite(a)&&std::fabs(a-b)<tol;};
    //(an NZGD2000 reference 1 cm south and 2 cm east of the result's
    //NZGD2000 position, 3 cm lower: the result is 1 cm north, 2 cm west and
    //3 cm up of it, whatever its ITRF2020 is (about a metre away))
    const double mlat=111034.0,mlon=111320.0*std::cos(-41.2849523*3.14159265358979323846/180);
    pppjob::Reference nz;
    nz.name="Roof";
    nz.datum="NZGD2000";
    nz.datum_text="NZGD2000";
    nz.lat=r.nz_lat-0.01/mlat;
    nz.lon=r.nz_lon+0.02/mlon;
    nz.h=r.nz_h-0.03;
    pppjob::Comparison c=pppjob::compare(r,nz);
    CHECK(c.ok&&c.same_datum&&c.datum=="NZGD2000"&&!c.need_move);
    CHECK(near(c.north,0.01,2e-4)&&near(c.east,-0.02,2e-4)&&near(c.up,0.03,1e-4));
    CHECK(c.note.contains("NZGD2000")&&c.note.contains("20180701"));
    //(no height: up isn't compared)
    pppjob::Reference flat=nz;
    flat.h=qQNaN();
    c=pppjob::compare(r,flat);
    CHECK(c.ok&&!std::isfinite(c.up)&&near(c.north,0.01,2e-4));
    //(the result without NZGD2000: its ITRF2020, and the note says what's in it)
    c=pppjob::compare(old,nz);
    CHECK(c.ok&&!c.same_datum&&c.datum=="ITRF2020"&&c.note.contains("no NZGD2000"));
    c=pppjob::compare(away,nz);
    CHECK(c.ok&&!c.same_datum&&c.note.contains("outside"));
    //(an ITRF2020 reference at the result's own epoch: compared as it is)
    double rlat=0,rlon=0,rh=0;
    geodesy::ecef_to_lla(r.xyz[0],r.xyz[1],r.xyz[2],rlat,rlon,rh);
    pppjob::Reference it;
    it.name="P1";
    it.datum="ITRF2020";
    it.lat=rlat;
    it.lon=rlon;
    it.h=rh-0.05;
    it.epoch=r.epoch.addSecs(3600);
    c=pppjob::compare(r,it);
    CHECK(c.ok&&c.same_datum&&c.datum=="ITRF2020"&&!c.need_move&&near(c.up,0.05,1e-6)&&near(c.east,0,1e-6));
    //(a year before: moved to the result's epoch by gnss_datum first)
    it.epoch=r.epoch.addDays(-365);
    c=pppjob::compare(r,it);
    CHECK(!c.ok&&c.need_move&&c.waiting&&c.move_from==it.epoch&&c.move_to==r.epoch);
    pppjob::MovedReference mv;
    mv.ok=true;
    //(moved 3 cm north-east-ish: the result is then that much the other way)
    double x0=0,y0=0,z0=0;
    geodesy::lla_to_ecef(rlat+0.03/mlat,rlon+0.04/mlon,rh,x0,y0,z0);
    mv.xyz[0]=x0;
    mv.xyz[1]=y0;
    mv.xyz[2]=z0;
    c=pppjob::compare(r,it,&mv);
    CHECK(c.ok&&c.same_datum&&c.datum=="ITRF2020"&&near(c.north,-0.03,2e-4)&&near(c.east,-0.04,2e-4)&&c.note.contains("moved"));
    pppjob::MovedReference bad;
    bad.error="no deformation model in the cache";
    c=pppjob::compare(r,it,&bad);
    CHECK(c.ok&&!c.same_datum&&c.note.contains("no deformation model in the cache")&&c.note.contains("1.0 years"));
    //(no model at the result: compared as it is, said)
    c=pppjob::compare(old,it);
    CHECK(c.ok&&!c.same_datum&&!c.need_move&&c.note.contains("no deformation model here"));
    //(WGS84 is taken as ITRF2020; one whose datum isn't known (a point
    //dropped on the map by a build before 9 Dec, its datum "map", is one)
    //is compared as it is)
    pppjob::Reference w=it;
    w.datum="WGS84";
    w.epoch=r.epoch;
    c=pppjob::compare(r,w);
    CHECK(c.ok&&c.same_datum&&c.note.contains("WGS84 is taken as ITRF2020"));
    w.datum="map";
    w.datum_text="map";
    c=pppjob::compare(r,w);
    CHECK(c.ok&&!c.same_datum&&c.note.contains("Its datum (map) isn't known here"));
    w.datum=QString();
    w.datum_text="the base's";
    c=pppjob::compare(r,w);
    CHECK(c.ok&&!c.same_datum&&c.note.contains("the base's"));
    //(an unknown epoch)
    pppjob::Reference ue=it;
    ue.epoch=QDateTime();
    c=pppjob::compare(r,ue);
    CHECK(c.ok&&!c.same_datum&&c.note.contains("epoch isn't known"));

    //---- gnss_datum's command line for a move, and its answers
    const QStringList a=pppjob::datum_move_args("/c",it,it.epoch,r.epoch);
    CHECK(a.value(0)=="--cache"&&a.value(1)=="/c"&&a.contains("--cache-only")&&a.contains("--no-geoid")&&a.contains("--json"));
    const int xi=a.indexOf("--xyz");
    CHECK(xi>=0&&std::fabs(a.value(xi+1).toDouble()-r.xyz[0])<0.06&&std::fabs(a.value(xi+3).toDouble()-r.xyz[2])<0.06);
    CHECK(a.value(a.indexOf("--epoch")+1)=="2025-12-06T09:20:15");
    CHECK(a.value(a.indexOf("--to-epoch")+1)=="2026-12-06T09:20:15");
    pppjob::MovedReference m=pppjob::parse_datum_move(
        "{\"epoch\": \"2025-12-06T09:20:15Z\", \"moved\": {\"epoch\": \"2026-12-06T09:20:15Z\","
        " \"xyz\": [-4779860.9800, 437125.2600, -4186286.2100], \"lat\": -41.28, \"lon\": 174.77, \"h\": 48.5}}\n");
    CHECK(m.ok&&std::fabs(m.xyz[1]-437125.26)<1e-6);
    m=pppjob::parse_datum_move("{\"error\": \"LINZ's model isn't in the cache\"}\n");
    CHECK(!m.ok&&m.error.contains("isn't in the cache"));
    m=pppjob::parse_datum_move("not json");
    CHECK(!m.ok&&!m.error.isEmpty());

    //---- the Datums page's files, from gnss_datum --check --json
    pppjob::DatumFile fm,fg;
    CHECK(pppjob::parse_datum_files(
        "{\"model\": {\"kind\": \"DEFMODEL\", \"file\": \"nzgd2000_deformation_20180701_full.zip\", \"path\": \"/c/datum/x.zip\","
        " \"source\": \"https://www.geodesy.linz.govt.nz/download/nzgd2000/nzgd2000_deformation_20180701_full.zip\","
        " \"cached\": true, \"bytes\": 8000166, \"downloaded\": \"2026-12-07T10:05:01Z\", \"loaded\": true,"
        " \"name\": \"NZGD2000 deformation model\", \"version\": \"20180701\", \"release_date\": \"2018-07-01\","
        " \"reason\": \"Added grids\", \"versions\": [\"20000101\", \"20180701\"], \"extent\": [158, 194, -58, -25],"
        " \"server\": {\"answered\": true, \"url\": \"https://x\", \"bytes\": 8000166, \"date\": \"2020-01-12T19:06:33Z\","
        " \"etag\": \"\\\"53f5\\\"\", \"state\": \"current\"}, \"verdict\": \"the cached copy is the source's\"},"
        " \"geoid\": {\"kind\": \"GEOID\", \"file\": \"nzgeoid2016_sid.zip\", \"path\": \"/c/datum/g.zip\", \"source\": \"s\","
        " \"cached\": false, \"loaded\": false, \"verdict\": \"not downloaded yet\"},"
        " \"licence\": \"(c) LINZ, CC BY 4.0\"}\n",fm,fg,err));
    CHECK(fm.cached&&fm.loaded&&fm.version=="20180701"&&fm.versions.size()==2&&fm.bytes==8000166);
    CHECK(fm.asked&&fm.answered&&fm.state=="current"&&fm.server_bytes==8000166);
    CHECK(fm.server_date==QDateTime(QDate(2020,1,12),QTime(19,6,33),QTimeZone::utc()));
    CHECK(fm.downloaded==QDateTime(QDate(2026,12,7),QTime(10,5,1),QTimeZone::utc()));
    CHECK(!fg.cached&&fg.state=="not-cached"&&!fg.asked);
    CHECK(pppjob::datum_file_text(fm).startsWith("Version 20180701 (released 1 Jul 2018), 8.0 MB, downloaded "));
    CHECK(pppjob::datum_file_text(fg).startsWith("Not downloaded yet"));
    CHECK(!pppjob::parse_datum_files("{\"error\": \"no cache\"}",fm,fg,err)&&err=="no cache");
    CHECK(!pppjob::parse_datum_files("[]",fm,fg,err));

    //(the Datums page's two ticks for the PPP tab's datums went on 8 Dec
    //2026: the tab shows ITRF2020 and the default datum. An old settings
    //file with their keys is read by the tab in gnss_gui_series_tests)
    QTemporaryDir tmp;
    CHECK(tmp.isValid());
    if(!tmp.isValid())return;

    //---- the datum step's line
    pppjob::Step s;
    CHECK(pppjob::parse_step("@step kind=datum state=missing note=outside%20New%20Zealand's%20model",s));
    CHECK(s.kind=="datum"&&s.state=="missing"&&s.note=="outside New Zealand's model");

#ifndef Q_OS_WIN
    //---- the defaults asked of gnss_ppp itself (sources --defaults), so the
    //GUI's list can't drift from the program's; a program that can't say
    //(an older build: its usage, exit 1) is refused, for the fallback
    {
        const QString good=QDir(tmp.path()).filePath("gnss_ppp_good");
        {
            QFile f(good);
            CHECK(f.open(QIODevice::WriteOnly));
            f.write("#!/bin/sh\n[ \"$1 $2\" = \"sources --defaults\" ] || exit 1\n"
                    "echo '# a comment'\necho 'SP3 wum-fin ftp://a/{week}/{file}'\n"
                    "echo 'DEFMODEL any https://www.geodesy.linz.govt.nz/download/nzgd2000/x.zip'\n");
        }
        QFile::setPermissions(good,QFile::ReadOwner|QFile::WriteOwner|QFile::ExeOwner);
        const QString old=QDir(tmp.path()).filePath("gnss_ppp_old");
        {
            QFile f(old);
            CHECK(f.open(QIODevice::WriteOnly));
            f.write("#!/bin/sh\necho 'usage: gnss_ppp fetch ...' >&2\nexit 1\n");
        }
        QFile::setPermissions(old,QFile::ReadOwner|QFile::WriteOwner|QFile::ExeOwner);
        QVector<pppjob::SourceRule> rules;
        CHECK(pppjob::sources_from_program(good,rules,err));
        CHECK(rules.size()==2&&rules.value(1).kind=="DEFMODEL"&&rules.value(0).tmpl=="ftp://a/{week}/{file}");
        CHECK(!pppjob::sources_from_program(old,rules,err)&&err.contains("older build"));
        CHECK(!pppjob::sources_from_program(QDir(tmp.path()).filePath("none"),rules,err));
        CHECK(!pppjob::sources_from_program(QString(),rules,err));
    }
#endif
    //(whatever is asked, the defaults have LINZ's two kinds, and the text
    //written for them says so)
    bool dm=false,ge=false;
    for(const pppjob::SourceRule &x:pppjob::default_sources()){dm=dm||(x.kind=="DEFMODEL");ge=ge||(x.kind=="GEOID");}
    CHECK(dm&&ge);
    CHECK(pppjob::sources_text(pppjob::builtin_sources()).contains("DEFMODEL GEOID"));
}

int main(int argc,char *argv[])
{
    QCoreApplication app(argc,argv);
    //(the times in UTC alone, the default (timeshown.h); local time in
    //brackets: gnss_gui_series_tests and _datum_tests)
    TimeShown::set_local_too(false);
    test_days();
    test_interval();
    test_files();
    test_epochs();
    test_commands();
    test_conversions();
    test_result();
    test_day_status();
    test_steps();
    test_sources();
    test_tiers();
    test_archived();
    test_last_epoch();
    test_plot_geometry();
    test_wording();
    test_settings();
    test_station();
    test_datums();
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_ppp_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_ppp_tests: all checks passed\n");
    return 0;
}
