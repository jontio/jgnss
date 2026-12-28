//gnss_gui_series_tests: the PPP time series (pppseries.h, pppseriesview.h)
//and the PPP tab's re-processing, offscreen, on synthetic RESULT files in
//the test's own folders (HOME and every XDG folder a temporary one: never
//the user's results, points or settings):
//  - the ordering: the days newest first across a year's end, two files of
//    one day one row, the table in that order, an archived result no row;
//  - the mean and the rejection: the weighted mean, its formal sigma, its
//    sigma from the scatter and the WRMS against hand-worked numbers; a day
//    far off dropped, with its reason; none dropped with too few days; a
//    short day far off but within its own sigma kept;
//  - the provisional days and why, what a day was made without (in the
//    cache now where gnss_ppp looks: the RESULT's path empty, as gnss_ppp
//    writes it), a 1 sigma from before the day's own and the table's
//    tooltip saying which each day has;
//  - the datums: each day and the combined position in every default datum
//    on a small model the test writes (NZGD2000 takes the plate's motion
//    out), and the survey point saved from it, its datum and epoch read back
//    from points.json;
//  - the re-run trigger: pick_rerun's rules; and the PPP tab with a
//    stand-in gnss_ppp (a shell script on the PATH) taking a near-real-time
//    day to the finals by itself, then mending a final day made without the
//    antenna file once it's in the cache (with Use only the cache too, and a
//    day without its ERP left then); a Stop holding the day processed by
//    itself, and the hold kept across a restart; a day whose sigma is from
//    before its own processed again for it, one an hour;
//  - the Result panel's height (9 Dec 2026): folded, no list, the heading
//    naming the best; the deleted results, the satellites and the biases a
//    line each; the plot beside the table when the panel is wide enough;
//    nothing dropped from view that isn't in a tooltip.
//  - Process when nothing has changed: gnss_ppp keeps the result, the Run
//    panel and the log say so with "Process again anyway" (--force), and
//    the automatic processing gets the same.

#include "geodesy.h"
#include "look.h"
#include "mapdatum.h"
#include "points.h"
#include "pppauto.h"
#include "pppdelete.h"
#include "pppjob.h"
#include "pppseries.h"
#include "pppseriesplot.h"
#include "pppseriesview.h"
#include "ppptab.h"
#include "receiverprocess.h"
#include "timeshown.h"
#include "timescan.h"
#include "unitscan.h"
#include "phrasewrap.h"

#include "../../src/gnss/datum.h"

#include <QApplication>
#include <QCheckBox>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QGroupBox>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QLabel>
#include <QListWidget>
#include <QMenu>
#include <QMessageBox>
#include <QPainter>
#include <QPixmap>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QSplitter>
#include <QStyle>
#include <QTabWidget>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTextLayout>
#include <QThread>
#include <QEventLoop>
#include <QProcessEnvironment>
#include <QTimer>
#include <QTimeZone>
#include <QToolButton>

#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>

static int failures=0;
static QString tmp;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

#define NEAR(a,b,tol) do{\
    const double a_=(a),b_=(b);\
    if(!(std::fabs(a_-b_)<=(tol))){std::fprintf(stderr,"FAIL %s:%d: %s = %.12g, want %.12g (+-%g)\n",__FILE__,__LINE__,#a,a_,b_,(double)(tol));++failures;}\
}while(0)

static void write_file(const QString &path,const QByteArray &text)
{
    QDir().mkpath(QFileInfo(path).absolutePath());
    QFile f(path);
    if(f.open(QIODevice::WriteOnly))f.write(text);
}

//(the small model test_datum writes: 2 cm a year east and 3 north since
//2000 over 160-190 E, 30-50 S, as LINZ's layout)
static QString small_model(const QString &dir)
{
    const QString root=dir+"/small";
    const QByteArray head="version_added,version_revoked,reverse_patch,component,priority,min_lon,max_lon,min_lat,max_lat,"
                          "spatial_complete,min_date,max_date,time_complete,npoints1,npoints2,displacement_type,error_type,"
                          "max_displacement,spatial_model,time_function,time0,factor0,time1,factor1,decay,file1,description";
    QByteArray grid="lon,lat,de,dn\n";
    for(int j=0;j<3;j++)for(int i=0;i<4;i++)grid+=QByteArray::number(160+10*i)+","+QByteArray::number(-50+10*j)+",0.02,0.03\n";
    write_file(root+"/model/version.csv","version,release_date,reverse_patch,reason\n20000101,2000-01-01,N,first\n");
    write_file(root+"/model/metadata.csv","item,value\nmodel_name,Small test model\nversion,20000101\n");
    write_file(root+"/model/model.csv","submodel,version_added,version_revoked,reverse_patch,description\nndm,20000101,0,N,secular\n");
    write_file(root+"/model/ndm/component.csv",head+"\n20000101,0,N,0,0,160,190,-50,-30,N,0,0,Y,4,3,horizontal,none,0.1,llgrid,"
                                                "velocity,2000-01-01,0,2001-01-01,1,0,grid.csv,velocity\n");
    write_file(root+"/model/ndm/grid.csv",grid);
    return root;
}

// ------------------------------------------------------- synthetic results

//(a day's RESULT as gnss_ppp writes it, the parts the GUI reads)
struct Fake
{
    QDate day;
    double xyz[3]={0,0,0};
    double sigma[3]={0.002,0.0015,0.005};
    QString set="wum-fin";
    QString sp3;                    //(empty: the set's own name for the day)
    QString ar="fixed";
    QStringList degraded;
    bool erp=true,bia=true;
    QString antex,gpt3;
    QDateTime epoch;                //(the mean epoch; invalid: the day's noon)
    QDateTime first;                //(the data's first epoch; invalid: the day's start)
    QDateTime last;                 //(the data's last epoch; invalid: the day's end)
    qint64 epochs=2880;
    bool nz=false;                  //(the run's own NZGD2000)
    double nz_llh[3]={0,0,0};
    double geoid=qQNaN();
    //(its 1 sigma as gnss_ppp wrote it before 8 Dec 2026: no kind, the
    //formal one times sqrt(k); else the day's own in BLOCKS hour blocks,
    //the k one beside K_SIGMA (NaN: half the sigma))
    bool old_sigma=false;
    int blocks=24;
    double k_sigma[3]={qQNaN(),qQNaN(),qQNaN()};
    //(a near-real-time run's account, extra.nrt, when NRT_UNTIL is valid:
    //the data's last epoch before the cut, the hours left out, and the
    //run's provisional reason)
    QDateTime nrt_until,data_last;
    double nrt_left=0;
    bool nrt_half=false;
    //(from 8 Dec 2026: the window on the run's predicted part (NaN: not
    //written, as older runs), the hours used on it and how far past the
    //observed end the last epoch is)
    double nrt_window=qQNaN(),nrt_pred=0,nrt_past=qQNaN();
    QString nrt_note;
};

static QString yyyyddd(const QDate &d)
{
    return QString("%1%2").arg(d.year()).arg(d.dayOfYear(),3,10,QChar('0'));
}

static QByteArray result_json(const Fake &f)
{
    QJsonObject sol;
    sol["xyz"]=QJsonArray{f.xyz[0],f.xyz[1],f.xyz[2]};
    sol["sigma_enu"]=QJsonArray{f.sigma[0],f.sigma[1],f.sigma[2]};
    sol["sigma_scale"]=4.0;
    if(f.old_sigma)sol["sigma_formal_enu"]=QJsonArray{f.sigma[0]/2,f.sigma[1]/2,f.sigma[2]/2};
    else
    {
        //(as gnss_ppp writes it now: the blocks one, the formal and k ones
        //beside, the k one half of it)
        sol["sigma_kind"]="blocks";
        sol["sigma_block_minutes"]=60;
        sol["sigma_blocks"]=f.blocks;
        sol["sigma_blocks_plain"]=0;
        sol["sigma_formal_enu"]=QJsonArray{f.sigma[0]/4,f.sigma[1]/4,f.sigma[2]/4};
        if(std::isfinite(f.k_sigma[0]))sol["sigma_k_enu"]=QJsonArray{f.k_sigma[0],f.k_sigma[1],f.k_sigma[2]};
        else sol["sigma_k_enu"]=QJsonArray{f.sigma[0]/2,f.sigma[1]/2,f.sigma[2]/2};
        sol["sigma_blocks_enu"]=QJsonArray{f.sigma[0],f.sigma[1],f.sigma[2]};
    }
    sol["date"]=f.day.toString(Qt::ISODate);
    sol["station"]="TEST";
    sol["n_epochs"]=(double)f.epochs;
    sol["n_arcs"]=100;
    sol["n_arcs_used"]=98;
    sol["n_rejected"]=0;
    sol["iterations"]=3;
    sol["sigma0"]=1.0;
    QJsonObject ar;
    ar["state"]=f.ar;
    ar["why"]=(f.ar=="fixed")?"":"the near-real-time products have no phase biases for GPS L5";
    ar["wide_lanes"]=50;
    ar["narrow_lanes"]=45;
    ar["single_differences"]=48;
    ar["eligible"]=52;
    ar["ratio"]=5.0;
    ar["success"]=0.999;
    QJsonObject ex;
    ex["year"]=f.day.year();
    ex["doy"]=f.day.dayOfYear();
    ex["frame"]="arp";
    ex["set"]=f.set;
    QString sp3=f.sp3;
    if(sp3.isEmpty())
        //(names put together, not by arg(): "%10600" is placeholder 10)
        sp3=(f.set=="wum-nrt")?"WUM0MGXNRT_"+yyyyddd(f.day.addDays(-1))+"0600_02D_05M_ORB.SP3"
           :QString("WUM0MGX")+((f.set=="wum-rap")?"RAP":"FIN")+"_"+yyyyddd(f.day)+"0000_01D_05M_ORB.SP3";
    ex["sp3"]="/cache/"+sp3;
    ex["clk"]="/cache/clk.CLK";
    ex["erp"]=f.erp?QString("/cache/erp.ERP"):QString();
    ex["bia"]=f.bia?QString("/cache/osb.BIA"):QString();
    //(as gnss_ppp writes them: the file used, empty when the run went
    //without it (read_support_file clears the path))
    ex["antex"]=f.degraded.contains("no antenna file")?QString():(f.antex.isEmpty()?QString("/cache/antex/igs20.atx"):f.antex);
    ex["gpt3"]=f.degraded.contains("no GPT3 grid")?QString():(f.gpt3.isEmpty()?QString("/cache/gpt3/gpt3_1.grd"):f.gpt3);
    QJsonArray deg;
    for(const QString &d:f.degraded)deg.append(d);
    ex["degraded"]=deg;
    ex["systems"]=QJsonArray{"gps","gal","bds"};
    ex["system"]=QJsonObject{{"G",QJsonObject{{"satellites",10},{"observations",20000}}},
                             {"E",QJsonObject{{"satellites",9},{"observations",18000}}},
                             {"C",QJsonObject{{"satellites",8},{"observations",15000}}}};
    const QDateTime first=f.first.isValid()?f.first:QDateTime(f.day,QTime(0,0),QTimeZone::utc());
    const QDateTime last=f.last.isValid()?f.last:QDateTime(f.day,QTime(23,59,30),QTimeZone::utc());
    ex["first_epoch"]=first.toString("yyyy-MM-ddTHH:mm:ss");
    ex["last_epoch"]=last.toString("yyyy-MM-ddTHH:mm:ss");
    if(f.nrt_until.isValid())
    {
        ex["nrt"]=QJsonObject{{"run","x"},{"observed_until",f.nrt_until.toString("yyyy-MM-ddTHH:mm:ss")},
                              {"data_last_epoch",f.data_last.toString("yyyy-MM-ddTHH:mm:ss")},
                              {"epochs_left_out",(double)(int)(f.nrt_left*120)},{"hours_left_out",f.nrt_left},
                              {"more_than_half_left_out",f.nrt_half},{"allow_predicted",false},{"hours_predicted",f.nrt_pred}};
        if(std::isfinite(f.nrt_window))
        {
            QJsonObject n=ex["nrt"].toObject();
            n["predicted_window_hours"]=f.nrt_window;
            if(std::isfinite(f.nrt_past))n["predicted_past_end_hours"]=f.nrt_past;
            ex["nrt"]=n;
        }
        if(!f.nrt_note.isEmpty())ex["provisional"]=QJsonArray{f.nrt_note};
    }
    QJsonObject o;
    o["solution"]=sol;
    o["ar"]=ar;
    o["extra"]=ex;
    QJsonObject dt;
    const QDateTime ep=f.epoch.isValid()?f.epoch:QDateTime(f.day,QTime(12,0),QTimeZone::utc());
    dt["epoch"]=ep.toUTC().toString(Qt::ISODate);
    if(f.nz)
    {
        dt["nzgd2000"]=QJsonObject{{"lat",f.nz_llh[0]},{"lon",f.nz_llh[1]},{"h",f.nz_llh[2]}};
        if(std::isfinite(f.geoid))
            dt["nzvd2016"]=QJsonObject{{"height",f.nz_llh[2]-f.geoid},{"geoid_height",f.geoid}};
        dt["model"]=QJsonObject{{"version","20000101"}};
    }
    else dt["note"]="outside the test's model";
    o["datums"]=dt;
    return QJsonDocument(o).toJson(QJsonDocument::Compact);
}

static pppjob::Result parsed(const Fake &f)
{
    pppjob::Result r;
    QString err;
    const bool ok=pppjob::parse_result(result_json(f),r,err);
    CHECK(ok);
    return r;
}

static pppseries::Input input_of(const Fake &f,const QString &name=QString())
{
    pppseries::Input in;
    in.day=f.day;
    in.name=name.isEmpty()?"TEST00NZL_R_"+yyyyddd(f.day)+"0000_01D_30S_MO.rnx":name;
    in.result=parsed(f);
    in.interval=30;
    return in;
}

//(the NZGD2000 point every synthetic day is near, inside the small model)
static const double kPoint[3]={-37.0,174.75,51.0};

//(a day's ITRF2020 at its epoch, the point moved by E, N, U metres in
//NZGD2000 first: what a perfect run would give there, plus that error; and
//that NZGD2000, LLH)
static void itrf_of(const gnss::DeformationModel &lib,const QDateTime &epoch,double e,double n,double u,double xyz[3],
                    double llh[3])
{
    double x0=0,y0=0,z0=0;
    geodesy::enu_to_ecef(e,n,u,kPoint[0],kPoint[1],kPoint[2],x0,y0,z0);
    geodesy::ecef_to_lla(x0,y0,z0,llh[0],llh[1],llh[2]);
    const bool ok=gnss::nzgd2000_to_itrf2020(lib,llh,MapDatum::mjd_of(epoch),xyz);
    CHECK(ok);
}

// ---------------------------------------------------------------- ordering

static void test_ordering()
{
    //(the files as the Days list has them, newest modified first: not the
    //days' order; a year's end; a day's second file (gzipped))
    QVector<pppseries::Input> in;
    const QDate days[]={QDate(2026,12,31),QDate(2027,1,2),QDate(2026,12,30),QDate(2027,1,1)};
    for(const QDate &d:days)
    {
        Fake f;
        f.day=d;
        geodesy::lla_to_ecef(kPoint[0],kPoint[1],kPoint[2],f.xyz[0],f.xyz[1],f.xyz[2]);
        in<<input_of(f);
    }
    {
        Fake f;
        f.day=QDate(2026,12,31);
        geodesy::lla_to_ecef(kPoint[0],kPoint[1],kPoint[2],f.xyz[0],f.xyz[1],f.xyz[2]);
        in<<input_of(f,"TEST00NZL_R_20263650000_01D_30S_MO.rnx.gz");
    }
    MapDatum md;
    md.set_display(MapDatum::ShowItrf2020Own);
    const pppseries::Series s=pppseries::build(in,md);
    CHECK(s.rows.size()==4);
    if(s.rows.size()==4)
    {
        CHECK(s.rows[0].in.day==QDate(2027,1,2));
        CHECK(s.rows[1].in.day==QDate(2027,1,1));
        CHECK(s.rows[2].in.day==QDate(2026,12,31));
        CHECK(s.rows[3].in.day==QDate(2026,12,30));
        //(the day's first file kept: the one the Days list has first)
        CHECK(s.rows[2].in.name=="TEST00NZL_R_20263650000_01D_30S_MO.rnx");
    }
    //(the table in the same order)
    PppSeriesView view(nullptr);
    view.set_days(in,true);
    QTableWidget *t=view.table_widget();
    CHECK(t->rowCount()==4);
    for(int r=0;r+1<t->rowCount();r++)
        CHECK(t->item(r,0)->data(Qt::UserRole).toDate()>t->item(r+1,0)->data(Qt::UserRole).toDate());
    //(an archived result is a day's earlier one, not a day: only the day's
    //RESULT_YYYYDDD.json is its row)
    const QString rdir=tmp+"/order_results";
    Fake f;
    f.day=QDate(2026,12,6);
    geodesy::lla_to_ecef(kPoint[0],kPoint[1],kPoint[2],f.xyz[0],f.xyz[1],f.xyz[2]);
    write_file(rdir+"/RESULT_2026340.json",result_json(f));
    Fake g=f;
    g.set="wum-nrt";
    write_file(rdir+"/RESULT_2026340_wum-nrt_20263391400.json",result_json(g));
    const pppjob::DayStatus ds=pppjob::day_status(rdir,QDate(2026,12,6));
    CHECK(ds.state==pppjob::DayState::Processed);
    CHECK(ds.result.set=="wum-fin");
    CHECK(pppjob::archived_results(rdir,QDate(2026,12,6)).size()==1);
    std::printf("ordering: 4 days newest first across a year's end, a day's two files one row, the table the same\n");
}

// --------------------------------------------------- the mean and rejection

static pppseries::Sample sample(double e,double n,double u,double se,double sn,double su)
{
    pppseries::Sample s;
    s.x[0]=e;
    s.x[1]=n;
    s.x[2]=u;
    s.s[0]=se;
    s.s[1]=sn;
    s.s[2]=su;
    return s;
}

static void test_mean_and_rejection()
{
    //(five days 1 to 5 mm, a mm sigma each: mean 3 mm, formal 1/sqrt(5) mm,
    //the scatter's variance factor sqrt(10/4), WRMS sqrt(5/4*10/5) mm)
    {
        QVector<pppseries::Sample> s;
        for(int i=1;i<=5;i++)s<<sample(i*1e-3,i*1e-3,i*1e-3,1e-3,1e-3,1e-3);
        const pppseries::Fit f=pppseries::combine(s);
        CHECK(f.judged);
        CHECK(f.n==5);
        for(int c=0;c<3;c++)
        {
            NEAR(f.mean[c],3e-3,1e-12);
            NEAR(f.sigma_formal[c],1e-3/std::sqrt(5.0),1e-12);
            NEAR(f.sigma[c],1e-3/std::sqrt(5.0)*std::sqrt(10.0/4.0),1e-12);
            NEAR(f.scatter[c],std::sqrt(2.5)*1e-3,1e-12);
        }
    }
    //(two days, 0 and 10 mm with sigmas 1 and 2 mm: weights 4 to 1, mean
    //2 mm; the factor sqrt(20) makes the sigma 4 mm, the WRMS sqrt(32) mm;
    //too few to judge)
    {
        QVector<pppseries::Sample> s;
        s<<sample(0,0,0,1e-3,1e-3,1e-3)<<sample(0.01,0.01,0.01,2e-3,2e-3,2e-3);
        const pppseries::Fit f=pppseries::combine(s);
        CHECK(!f.judged);
        CHECK(f.n==2);
        NEAR(f.mean[0],2e-3,1e-12);
        NEAR(f.sigma_formal[0],1.0/std::sqrt(1.25e6),1e-12);
        NEAR(f.sigma[0],4e-3,1e-12);
        NEAR(f.scatter[0],std::sqrt(3.2e-5),1e-12);
    }
    //(days that agree better than their sigmas say: the sigma stays the
    //formal one, never below)
    {
        QVector<pppseries::Sample> s;
        for(int i=0;i<6;i++)s<<sample(0,0,0,1e-3,1e-3,1e-3);
        const pppseries::Fit f=pppseries::combine(s);
        NEAR(f.sigma[0],1e-3/std::sqrt(6.0),1e-12);
        NEAR(f.scatter[0],0,1e-15);
    }
    //(ten days of a couple of mm, and one 30 mm north: it's dropped, said
    //so, and the mean is the ten's)
    const double e10[]={0.5,-1.2,1.8,-0.7,0.3,-1.5,1.1,-0.4,0.9,-0.8};
    {
        QVector<pppseries::Sample> s;
        double sum_n=0;
        for(int i=0;i<10;i++)
        {
            s<<sample(e10[i]*1e-3,e10[9-i]*1e-3,3*e10[i]*1e-3,1e-3,1e-3,3e-3);
            sum_n+=e10[9-i]*1e-3;
        }
        s<<sample(0.2e-3,30e-3,1e-3,1e-3,1e-3,3e-3);
        const pppseries::Fit f=pppseries::combine(s);
        CHECK(f.judged);
        CHECK(f.n==10);
        CHECK(!f.used[10]);
        for(int i=0;i<10;i++)CHECK(f.used[i]);
        NEAR(f.mean[1],sum_n/10,1e-12);
        CHECK(f.why[10].contains("north of the rest's mean"));
        CHECK(f.why[10].startsWith("30 mm"));
        std::printf("a day 30 mm north of ten days of a couple of mm: dropped, \"%s\"\n",qPrintable(f.why[10]));
    }
    //(fewer than five days: none dropped, however far)
    {
        QVector<pppseries::Sample> s;
        for(int i=0;i<3;i++)s<<sample(e10[i]*1e-3,e10[i]*1e-3,e10[i]*1e-3,1e-3,1e-3,1e-3);
        s<<sample(0,0.05,0,1e-3,1e-3,1e-3);
        const pppseries::Fit f=pppseries::combine(s);
        CHECK(!f.judged);
        CHECK(f.n==4);
    }
    //(a short day 30 mm north, its own sigma 20 mm: within it, kept, its
    //weight a hundredth of each other day's)
    {
        QVector<pppseries::Sample> s;
        for(int i=0;i<10;i++)s<<sample(e10[i]*1e-3,e10[9-i]*1e-3,3*e10[i]*1e-3,1e-3,1e-3,3e-3);
        s<<sample(0,30e-3,0,20e-3,20e-3,20e-3);
        const pppseries::Fit f=pppseries::combine(s);
        CHECK(f.n==11);
        CHECK(f.used[10]);
    }
    //(a session inside one clock hour from a build of 8 Dec morning: its
    //block sigma from one block, 0.001 mm, 50 mm north of three whole days
    //(2, 1.5, 5 mm). Too few days to judge, so none dropped: weighed by its
    //own sigma (0.1 mm at least) it outweighed each day 900 times and the
    //combined position landed on it; weighed by its formal one times
    //sqrt(k), 0.1 m, it hardly counts)
    {
        MapDatum md;
        md.set_display(MapDatum::ShowItrf2020Own);
        QVector<pppseries::Input> in;
        for(int i=0;i<3;i++)
        {
            Fake f;
            f.day=QDate(2026,12,1+i);
            geodesy::lla_to_ecef(kPoint[0],kPoint[1],kPoint[2],f.xyz[0],f.xyz[1],f.xyz[2]);
            in<<input_of(f);
        }
        Fake s;
        s.day=QDate(2026,12,8);
        s.blocks=1;
        for(int c=0;c<3;c++)s.sigma[c]=1e-6;
        s.k_sigma[0]=0.12;
        s.k_sigma[1]=0.10;
        s.k_sigma[2]=0.40;
        {
            double x=0,y=0,z=0;
            geodesy::enu_to_ecef(0,0.05,0,kPoint[0],kPoint[1],kPoint[2],x,y,z);
            s.xyz[0]=x;
            s.xyz[1]=y;
            s.xyz[2]=z;
        }
        in<<input_of(s);
        const pppseries::Series ser=pppseries::build(in,md);
        CHECK(ser.combined.ok&&(ser.combined.days==4)&&!ser.combined.judged);
        double de=0,dn=0,du=0;
        {
            double x=0,y=0,z=0;
            geodesy::lla_to_ecef(ser.combined.lat,ser.combined.lon,ser.combined.h,x,y,z);
            geodesy::ecef_to_enu(x,y,z,kPoint[0],kPoint[1],kPoint[2],de,dn,du);
        }
        NEAR(dn,0,0.0005);
        CHECK((ser.rows.size()==4)&&(ser.rows[0].in.day==s.day)&&(ser.rows[0].weight_sigma[1]==0.10)&&
              (ser.rows[0].sigma[1]==1e-6)&&(ser.rows[1].weight_sigma[1]==ser.rows[1].sigma[1]));
        CHECK(ser.rows.value(0).provisional_why.contains("its 1 sigma is from 1 hour block, too few to tell"));
        std::printf("a partial-hour day's sigma of nought, 50 mm north of three whole days: the combined position %.2f mm "
                    "north of theirs (weighed by its formal sigma times sqrt(k))\n",dn*1e3);
    }
    //(the rule's constants: as the header says, and the small-sample factor)
    CHECK(pppseries::drop_k==3.5);
    CHECK(pppseries::min_days_to_judge==5);
    NEAR(pppseries::mad_factor(5),1.206,1e-12);
    NEAR(pppseries::mad_factor(20),20/19.2,1e-12);
    std::printf("the mean, its sigmas and the scatter as worked by hand; the outlier rule\n");
}

// ------------------------------------------------------------- provisional

static void test_provisional()
{
    MapDatum md;
    md.set_display(MapDatum::ShowItrf2020Own);
    auto row_of=[&](const pppseries::Input &in)
    {
        const pppseries::Series s=pppseries::build({in},md);
        return s.rows.value(0);
    };
    Fake f;
    f.day=QDate(2026,12,1);
    geodesy::lla_to_ecef(kPoint[0],kPoint[1],kPoint[2],f.xyz[0],f.xyz[1],f.xyz[2]);
    //(a final, whole: not provisional)
    {
        const pppseries::Row r=row_of(input_of(f));
        CHECK(!r.provisional);
        CHECK(r.missing.isEmpty());
        CHECK(r.tier==pppjob::Tier::Final);
        CHECK(r.satellites==27);
        NEAR(r.hours,24.0,1e-9);
    }
    //(near-real-time: with the upgrades it's waiting for)
    {
        Fake g=f;
        g.set="wum-nrt";
        const pppseries::Row r=row_of(input_of(g));
        CHECK(r.provisional);
        CHECK(r.provisional_why.value(0).startsWith("preliminary products; rapid due about 2 Dec UTC; final due about 15 Dec UTC"));
        pppseries::Input in=input_of(g);
        in.found=pppjob::Tier::Final;
        CHECK(row_of(in).provisional_why.value(0).contains("final now out"));
    }
    {
        Fake g=f;
        g.set="wum-rap";
        CHECK(row_of(input_of(g)).provisional_why.value(0)=="rapid products; final due about 15 Dec UTC");
    }
    //(made without the antenna file, the ERP, the code biases)
    {
        Fake g=f;
        g.degraded={"no antenna file","no GPT3 grid"};
        g.erp=false;
        g.bia=false;
        const pppseries::Row r=row_of(input_of(g));
        CHECK(r.provisional);
        CHECK(r.missing==QStringList({"the antenna file","the troposphere grid (GPT3)","the Earth rotation file (ERP)",
                                      "the satellites' code biases (BIA)"}));
        CHECK(r.provisional_why.value(0)=="made without the antenna file, the troposphere grid (GPT3), the Earth rotation "
                                          "file (ERP) and the satellites' code biases (BIA)");
        //(code biases a set's sources don't have aren't missing)
        pppseries::Input in=input_of(g);
        in.has_bia=false;
        CHECK(!row_of(in).missing.contains("the satellites' code biases (BIA)"));
    }
    //(what the antenna file and GPT3 grid were made without, in the cache
    //now: from the cache, where gnss_ppp looks (the RESULT's path empty, as
    //a run that went without writes it); an ERP never is)
    {
        const QString cache=tmp+"/prov_cache";
        Fake g=f;
        g.degraded={"no antenna file"};
        const pppjob::Result r=parsed(g);
        CHECK(r.antex.isEmpty());
        const QStringList m=pppseries::missing_parts(r,true);
        CHECK(!pppseries::missing_in_cache(r,m,cache));
        write_file(cache+"/antex/igs20.atx","antenna\n");
        CHECK(pppseries::missing_in_cache(r,m,cache));
        CHECK(!pppseries::missing_in_cache(r,m,tmp+"/another_cache"));
        //(the GPT3 grid too, both: each must be there)
        Fake h=g;
        h.degraded={"no antenna file","no GPT3 grid"};
        const pppjob::Result r3=parsed(h);
        const QStringList m3=pppseries::missing_parts(r3,true);
        CHECK(!pppseries::missing_in_cache(r3,m3,cache));
        write_file(cache+"/gpt3/gpt3_1.grd","grid\n");
        CHECK(pppseries::missing_in_cache(r3,m3,cache));
        g.erp=false;
        const pppjob::Result r2=parsed(g);
        CHECK(!pppseries::missing_in_cache(r2,pppseries::missing_parts(r2,true),cache));
    }
    //(a result from before the run said its ERP and BIA: nothing judged
    //missing)
    {
        pppjob::Result r=parsed(f);
        r.erp.clear();
        r.erp_said=false;
        r.bia.clear();
        r.bia_said=false;
        CHECK(pppseries::missing_parts(r,true).isEmpty());
    }
    //(its products not recorded; still being written; data added since)
    {
        Fake g=f;
        g.set="";
        CHECK(row_of(input_of(g)).provisional_why.value(0)=="its products aren't recorded");
        pppseries::Input in=input_of(f);
        in.today=true;
        CHECK(row_of(in).provisional_why.value(0)=="its day is still being written");
        Fake h=f;
        h.last=QDateTime(f.day,QTime(10,0),QTimeZone::utc());
        pppseries::Input late=input_of(h);
        late.file_end=QDateTime(f.day,QTime(12,0),QTimeZone::utc());
        CHECK(row_of(late).provisional_why.value(0)=="the file has 2.0 h more data than was processed");
        //(the file's last epoch a few minutes on: not more data)
        late.file_end=QDateTime(f.day,QTime(10,1),QTimeZone::utc());
        CHECK(!row_of(late).provisional);
    }
    //(a near-real-time run observed only to 06:00 (the day before's 06:00
    //run), the data to 18:42: gnss_ppp left the rest out and says so. The
    //day is provisional for the run's own reason (not as "more data than
    //was processed": the file's last epoch is the one it read), and only a
    //run observing the file's last epoch, not the cut's, counts as the
    //fully observed one, so the tab processes it again)
    {
        Fake g=f;
        g.set="wum-nrt";
        g.last=QDateTime(f.day,QTime(6,0),QTimeZone::utc());
        g.nrt_until=QDateTime(f.day,QTime(6,0),QTimeZone::utc());
        g.data_last=QDateTime(f.day,QTime(18,42),QTimeZone::utc());
        g.nrt_left=12.7;
        g.nrt_half=true;
        g.nrt_note="NRT products observed until 06:00 UTC; 12.7 h left out; more than half of the data left out: "
                   "only 6.0 h of it is covered";
        const pppjob::Result r=parsed(g);
        CHECK(r.nrt_observed_until==g.nrt_until);
        CHECK(r.data_last_epoch==g.data_last);
        CHECK(std::fabs(r.nrt_hours_left_out-12.7)<1e-9);
        CHECK(r.nrt_more_than_half);
        CHECK(r.provisional_notes==QStringList{g.nrt_note});
        pppseries::Input in=input_of(g);
        in.file_end=g.data_last;
        const pppseries::Row row=row_of(in);
        CHECK(row.provisional);
        CHECK(row.provisional_why.contains(g.nrt_note));
        CHECK(!row.provisional_why.join("|").contains("more data than was processed"));
        CHECK(!pppjob::run_observes(r.sp3,r.data_last_epoch));
        CHECK(pppjob::run_observes("WUM0MGXNRT_"+yyyyddd(f.day.addDays(-1))+"1900_02D_05M_ORB.SP3",r.data_last_epoch));
        //(a result from before extra.nrt: nothing of it)
        const pppjob::Result old=parsed(f);
        CHECK(!old.nrt_observed_until.isValid()&&!old.data_last_epoch.isValid()&&old.provisional_notes.isEmpty());
    }
    //(a 1 sigma from before 8 Dec 2026 (no kind: the formal one times
    //sqrt(k)): provisional, as it weighs the day too much beside the days'
    //own; the table's tooltip says what each day's sigma is (until 8 Dec it
    //called every one "the formal one scaled by the residual autocorrelation")
    {
        Fake g=f;
        g.old_sigma=true;
        const pppseries::Row r=row_of(input_of(g));
        CHECK(r.provisional);
        CHECK(r.provisional_why.value(0)=="its 1 sigma is from before 8 Dec 2026 (smaller than its own, so it weighs too much)");
        CHECK(pppjob::sigma_outdated(parsed(g)));
        CHECK(!pppjob::sigma_outdated(parsed(f)));
        Fake h=f;
        h.day=QDate(2026,12,2);
        PppSeriesView view(nullptr);
        view.set_days({input_of(h),input_of(g)},true);
        QTableWidget *t=view.table_widget();
        int col=-1;
        for(int c=0;c<t->columnCount();c++)if(t->horizontalHeaderItem(c)->text().startsWith(QString::fromUtf8("σ")))col=c;
        CHECK((col>=0)&&(t->rowCount()==2));
        if((col>=0)&&(t->rowCount()==2))
        {
            //(the newest first: the day's own, in hour blocks; then the older kind)
            CHECK(t->item(0,col)->toolTip()==pppjob::sigma_tooltip(parsed(h)));
            CHECK(t->item(0,col)->toolTip().contains("60-minute blocks"));
            CHECK(t->item(1,col)->toolTip()==pppjob::sigma_tooltip(parsed(g)));
            CHECK(t->item(1,col)->toolTip().contains("before 8 December 2026"));
            CHECK(!t->horizontalHeaderItem(col)->toolTip().contains("scaled by the day's residual autocorrelation"));
        }
    }
    //(Leave out provisional days: the provisional one isn't combined)
    {
        Fake g=f;
        g.day=QDate(2026,12,2);
        g.set="wum-nrt";
        pppseries::Options o;
        o.finals_only=true;
        const pppseries::Series s=pppseries::build({input_of(f),input_of(g)},md,o);
        CHECK(s.combined.days==1);
        CHECK(s.rows[0].use==pppseries::Row::Use::LeftOut);
        CHECK(s.rows[0].use_why.contains("not final yet"));
        o.finals_only=false;
        o.excluded.insert(QDate(2026,12,1));
        const pppseries::Series t=pppseries::build({input_of(f),input_of(g)},md,o);
        CHECK(t.combined.days==1);
        CHECK(t.combined.provisional==1);
        CHECK(t.rows[1].use_why=="left out by you");
    }
    std::printf("provisional days: lesser products, made without something, still being written, data added since\n");
}

// ---------------------------------------------------- datums and the point

static void test_datums(const QString &model_root)
{
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(model_root,err));
    gnss::DeformationModel lib;
    std::string lerr;
    CHECK(lib.load(model_root.toStdString(),lerr));
    const double today=MapDatum::mjd_of(QDateTime(QDate(2026,12,8),QTime(12,0),QTimeZone::utc()));
    //(thirty days at the point, each with a few mm of error that averages
    //to nothing, at its noon; the ITRF2020 positions move 2.5 mm north over
    //them, as the plate does)
    QVector<pppseries::Input> in;
    double sum2[3]={0,0,0};
    const QDate d0(2026,11,1);
    for(int i=0;i<30;i++)
    {
        Fake f;
        f.day=d0.addDays(i);
        f.epoch=QDateTime(f.day,QTime(12,0),QTimeZone::utc());
        const double sgn=(i%2)?-1.0:1.0;
        const double e=sgn*0.002*((i/2)%3+1)/3.0,n=-sgn*0.0015*((i/2)%2?1:0.5),u=sgn*0.004;
        sum2[0]+=e*e;
        sum2[1]+=n*n;
        sum2[2]+=u*u;
        //(the run's own NZGD2000 and NZVD2016 too, as gnss_ppp writes them)
        itrf_of(lib,f.epoch,e,n,u,f.xyz,f.nz_llh);
        f.nz=true;
        f.geoid=34.0;
        in<<input_of(f);
    }
    //(the injected errors' own scatter: their mean is nought)
    const double want_scatter[3]={std::sqrt(30.0/29.0*sum2[0]/30),std::sqrt(30.0/29.0*sum2[1]/30),std::sqrt(30.0/29.0*sum2[2]/30)};
    //(the days' noons, 1 to 30 November: their mean is the 16th's midnight)
    const QDateTime mean_epoch(QDate(2026,11,16),QTime(0,0),QTimeZone::utc());
    //(every default datum the framework offers (its views): NZGD2000 and its
    //NZTM2000 grid kept as NZGD2000 at the days' mean epoch; ITRF2020 at its
    //own epoch at the mean epoch; WGS84 now and its UTM grid as WGS84 as at
    //today; ITRF2020 as at today as itself; ITRF2014 and the older ITRFs and
    //the plates' frames, which points don't keep, as ITRF2020 as at today,
    //said in the note)
    struct Want {MapDatum::Display d;QString datum;bool today;bool kept_as;};
    QVector<Want> wants;
    for(const MapDatum::Display d:MapDatum::displays())
    {
        const QString key=MapDatum::display_key(d);
        Want w{d,"ITRF2020",true,true};
        if((key=="nzgd2000")||(key=="nztm2000"))w={d,"NZGD2000",false,false};
        else if(key=="itrf2020-own")w={d,"ITRF2020",false,false};
        else if((key=="wgs84")||(key=="utm"))w={d,"WGS84",true,false};
        else if(key=="itrf2020-today")w={d,"ITRF2020",true,false};
        wants<<w;
    }
    CHECK(wants.size()>=6);
    for(const Want &w:wants)
    {
        md->set_display(w.d,today);
        const pppseries::Series s=pppseries::build(in,*md);
        const pppseries::Combined &c=s.combined;
        CHECK(c.ok);
        CHECK(c.epoch_free);
        CHECK(c.frame=="NZGD2000");
        CHECK(c.days==30);
        CHECK(c.dropped==0);
        //(the combined NZGD2000 is the point: the errors average out)
        double de=0,dn=0,du=0;
        {
            double x=0,y=0,z=0;
            geodesy::lla_to_ecef(c.lat,c.lon,c.h,x,y,z);
            geodesy::ecef_to_enu(x,y,z,kPoint[0],kPoint[1],kPoint[2],de,dn,du);
        }
        NEAR(std::hypot(de,dn),0,1e-5);
        NEAR(du,0,1e-5);
        //(the scatter is the errors', the plate's 2.5 mm taken out)
        for(int k=0;k<3;k++)NEAR(c.scatter[k],want_scatter[k],2e-5);
        //(the mean epoch: the days' middle)
        CHECK(std::llabs(c.mean_epoch.secsTo(mean_epoch))<=1);
        //(each day in the default datum as the map puts it)
        for(const pppseries::Row &r:s.rows)
        {
            const MapDatum::Placed p=md->place(MapDatum::Itrf2020,r.lat,r.lon,r.h,r.mjd,w.d);
            CHECK(r.shown.in_datum);
            NEAR(r.shown.lat,p.lat,1e-12);
            NEAR(r.shown.lon,p.lon,1e-12);
        }
        //(the survey point: the default datum, with its epoch)
        SurveyPoint sp;
        QString why;
        CHECK(pppseries::combined_point(s,*md,sp,why));
        CHECK(sp.datum==w.datum);
        CHECK(sp.mode==7);
        const QDateTime ep=QDateTime::fromString(sp.epoch,Qt::ISODate);
        CHECK(ep.isValid());
        if(w.today)CHECK(std::llabs(ep.secsTo(QDateTime(QDate(2026,12,8),QTime(12,0),QTimeZone::utc())))<=1);
        else CHECK(std::llabs(ep.secsTo(mean_epoch))<=1);
        //(where it is: the combined position put there by LINZ's model, as
        //the map puts it)
        const double ep_mjd=MapDatum::mjd_of(ep);
        if(w.datum=="NZGD2000")
        {
            NEAR(sp.lat,c.lat,1e-11);
            NEAR(sp.lon,c.lon,1e-11);
            NEAR(sp.h_msl,sp.h-34.0,1e-9);
            CHECK(sp.height_system=="nzvd2016");
        }
        else
        {
            const double llh[3]={c.lat,c.lon,c.h};
            double xyz[3];
            CHECK(gnss::nzgd2000_to_itrf2020(lib,llh,ep_mjd,xyz));
            double la=0,lo=0,hh=0;
            geodesy::ecef_to_lla(xyz[0],xyz[1],xyz[2],la,lo,hh);
            NEAR(sp.lat,la,2e-9);
            NEAR(sp.lon,lo,2e-9);
            NEAR(sp.h,hh,2e-4);
            CHECK(!std::isfinite(sp.h_msl));
        }
        //(a datum points don't keep: said, naming it)
        CHECK(sp.note.contains("kept in ITRF2020 as at today")==w.kept_as);
        if(w.kept_as)CHECK(sp.note.contains(md->display_name(w.d)));
        if(w.d==MapDatum::ShowItrf2014Today)CHECK(sp.note.contains("ITRF2014"));
        CHECK(sp.ppp.value("combined").toBool());
        CHECK(sp.ppp.value("days").toInt()==30);
        CHECK(sp.ppp.value("from").toString()=="2026-11-01");
        CHECK(sp.ppp.value("to").toString()=="2026-11-30");
        CHECK(sp.ppp.value("compared_in").toString()=="NZGD2000");
        NEAR(sp.sd_n,c.scatter[1],1e-12);
        NEAR(sp.sigma_v,c.sigma[2],1e-12);
        //(and the map puts the point back where the series shows it)
        const MapDatum::Placed back=md->place(sp,w.d);
        CHECK(back.in_datum);
        NEAR(back.lat,c.shown.lat,2e-9);
        NEAR(back.lon,c.shown.lon,2e-9);
        //(a grid view's northing and easting: UTM with its zone, 60S here)
        double ge=0,gn=0;
        QString zone;
        if(MapDatum::grid_display(w.d))
        {
            CHECK(MapDatum::grid_xy(w.d,c.shown.lat,c.shown.lon,ge,gn,&zone));
            if(w.d!=MapDatum::ShowNztm2000)CHECK(zone=="60S");
        }
        std::printf("default datum %s: the point kept in %s at %s\n",qPrintable(md->display_name(w.d)),
                    qPrintable(sp.datum),qPrintable(sp.epoch));
    }
    //(without the model, and runs without NZGD2000: compared in ITRF2020 at
    //each day's epoch, the plate's 2.5 mm north in the scatter; kept in
    //ITRF2020 at the mean epoch, and said why)
    {
        QVector<pppseries::Input> none=in;
        for(pppseries::Input &x:none)x.result.have_nzgd2000=false;
        MapDatum bare;
        bare.set_display(MapDatum::ShowNzgd2000,today);
        const pppseries::Series s=pppseries::build(none,bare);
        const pppseries::Combined &c=s.combined;
        CHECK(c.ok);
        CHECK(!c.epoch_free);
        CHECK(c.frame=="ITRF2020");
        //(1.42 mm against the errors' 1.18: the plate's 2.4 mm over the month)
        CHECK(c.scatter[1]>want_scatter[1]+0.00015);
        SurveyPoint sp;
        QString why;
        CHECK(pppseries::combined_point(s,bare,sp,why));
        CHECK(sp.datum=="ITRF2020");
        CHECK(std::llabs(QDateTime::fromString(sp.epoch,Qt::ISODate).secsTo(mean_epoch))<=1);
        CHECK(sp.note.contains("not in NZGD2000"));
        std::printf("without a model: compared in ITRF2020, north scatter %.2f mm (the errors' %.2f), kept in %s\n",
                    c.scatter[1]*1e3,want_scatter[1]*1e3,qPrintable(sp.datum));
    }
    //(the runs' own NZGD2000 when the map has no model: still epoch-free,
    //and shown as the run converted it)
    {
        MapDatum bare;
        bare.set_display(MapDatum::ShowNzgd2000,today);
        const pppseries::Series s=pppseries::build(in,bare);
        CHECK(s.combined.epoch_free);
        CHECK(s.rows[0].shown_from_result);
        CHECK(s.rows[0].shown.in_datum);
        for(int k=0;k<3;k++)NEAR(s.combined.scatter[k],want_scatter[k],2e-5);
        SurveyPoint sp;
        QString why;
        CHECK(pppseries::combined_point(s,bare,sp,why));
        CHECK(sp.datum=="NZGD2000");
        NEAR(sp.h_msl,sp.h-34.0,1e-9);
    }
    //(Save as survey point on the page: points.json has the point, its
    //datum and its epoch)
    md->set_display(MapDatum::ShowNzgd2000,today);
    {
        const QString file=tmp+"/series_points/points.json";
        QDir().mkpath(QFileInfo(file).absolutePath());
        SurveyPoints pts(nullptr,file);
        PppSeriesView view(&pts);
        view.set_days(in,true);
        QString msg;
        CHECK(view.save_point(&msg));
        CHECK(msg.contains("NZGD2000"));
        CHECK(pts.list().size()==1);
        SurveyPoints again(nullptr,file);
        CHECK(again.list().size()==1);
        if(again.list().size()==1)
        {
            const SurveyPoint &p=again.list()[0];
            CHECK(p.datum=="NZGD2000");
            CHECK(std::llabs(QDateTime::fromString(p.epoch,Qt::ISODate).secsTo(mean_epoch))<=1);
            CHECK(p.is_ppp());
            CHECK(positions_text(p)=="PPP 30 days, final");
            //(its name and note say its days are UTC's (the review of 9 Dec
            //2026: until then "PPP 30 days to 6 Dec 2026", a UTC day unsaid))
            std::printf("the combined point: \"%s\"; %s\n",qPrintable(p.name),qPrintable(p.note.left(80)));
            CHECK(p.name.startsWith("PPP 30 days to ")&&p.name.endsWith(" UTC"));
            CHECK(QRegularExpression("\\(\\d{1,2} \\w{3} \\d{4} to \\d{1,2} \\w{3} \\d{4} UTC\\)").match(p.note).hasMatch());
            NEAR(p.lat,view.series().combined.lat,1e-11);
        }
    }
}

// ------------------------------------------------------------------ the plot

//(the plot, offscreen: the days left to right, each found under the mouse;
//its scale the used days' (values and sigmas), so a day dropped 30 mm off
//doesn't squash them; a day left out greyed but drawn)
static void test_plot()
{
    PppSeriesPlot plot;
    plot.resize(600,360);
    QVector<PppSeriesPlot::Point> pts;
    const QDate d0(2026,11,1);
    for(int i=0;i<5;i++)
    {
        PppSeriesPlot::Point p;
        p.day=d0.addDays(i*2);
        p.d[0]=0.001*(i-2);
        p.d[1]=0.0005*(2-i);
        p.d[2]=0.002*(i%2?1:-1);
        p.s[0]=p.s[1]=0.001;
        p.s[2]=0.003;
        p.kind=(i==4)?PppSeriesPlot::Point::UsedProvisional:PppSeriesPlot::Point::Used;
        pts<<p;
    }
    PppSeriesPlot::Point far;
    far.day=d0.addDays(3);
    far.d[0]=0;
    far.d[1]=0.030;
    far.d[2]=0;
    far.s[0]=far.s[1]=0.001;
    far.s[2]=0.003;
    far.kind=PppSeriesPlot::Point::Dropped;
    pts<<far;
    const double scatter[3]={0.0012,0.0008,0.002},sigma[3]={0.0005,0.0004,0.001};
    plot.set_data(pts,scatter,sigma,"NZGD2000");
    //(north's half range from the used days: 1 mm plus a 1 mm sigma, with
    //room, not the dropped day's 30 mm)
    CHECK(plot.half_range(1)>=0.002);
    CHECK(plot.half_range(1)<0.01);
    CHECK(plot.half_range(2)>=0.005);
    //(across the plot: each day under the mouse once, in date order)
    QVector<QDate> seen;
    for(int x=0;x<600;x++)
    {
        const QDate d=plot.day_at(QPointF(x,100));
        if(d.isValid()&&(seen.isEmpty()||(seen.last()!=d)))seen<<d;
    }
    CHECK(seen.size()==6);
    for(int i=0;i+1<seen.size();i++)CHECK(seen[i]<seen[i+1]);
    //(it paints, with the dropped day beyond the scale as an arrow)
    QImage img(600,360,QImage::Format_ARGB32);
    plot.render(&img);
    CHECK(!img.isNull());
    std::printf("the plot: six days left to right; north's scale %.1f mm, not the dropped day's 30\n",plot.half_range(1)*1e3);
}

// ------------------------------------------------------- the re-run rules

static void test_rerun_rules()
{
    using pppseries::RerunDay;
    using pppseries::Why;
    pppseries::RerunRules r;
    r.now_ms=10LL*3600*1000*24;
    auto day=[](const QString &name,const QDate &d,pppjob::Tier t)
    {
        RerunDay x;
        x.name=name;
        x.day=d;
        x.processed=true;
        x.tier=t;
        return x;
    };
    //(a near-real-time day with the finals out: processed again for them)
    QVector<RerunDay> v{day("a",QDate(2026,12,1),pppjob::Tier::Nrt)};
    v[0].found=pppjob::Tier::Final;
    pppseries::Rerun p=pppseries::pick_rerun(v,r);
    CHECK((p.index==0)&&(p.why==Why::Upgrade)&&(p.tier==pppjob::Tier::Final));
    CHECK(pppseries::why_text(p.why,p.tier)=="final now out");
    //(the best tier first, then the newest day)
    v<<day("b",QDate(2026,12,5),pppjob::Tier::Nrt);
    v[1].found=pppjob::Tier::Rapid;
    CHECK(pppseries::pick_rerun(v,r).index==0);
    v[1].found=pppjob::Tier::Final;
    CHECK(pppseries::pick_rerun(v,r).index==1);
    //(a day that didn't reach it three times this session: left)
    v[1].upgrade_failures=3;
    CHECK(pppseries::pick_rerun(v,r).index==0);
    //(held: the setting off, a set of the user's, a run or look going, Stop)
    for(int k=0;k<4;k++)
    {
        pppseries::RerunRules h=r;
        if(k==0)h.auto_upgrade=false;
        if(k==1)h.auto_set=false;
        if(k==2)h.busy=true;
        if(k==3)h.hold_until_ms=r.now_ms+1000;
        CHECK(pppseries::pick_rerun(v,h).index<0);
        CHECK(!pppseries::held(h).isEmpty());
    }
    CHECK(pppseries::held(r).isEmpty());
    {
        pppseries::RerunRules h=r;
        h.hold_until_ms=r.now_ms-1;
        CHECK(pppseries::pick_rerun(v,h).index==0);
    }
    //(a near-real-time day's fully observed run)
    QVector<RerunDay> w{day("c",QDate(2026,12,6),pppjob::Tier::Nrt)};
    w[0].full_mark=true;
    w[0].fully_observed=false;
    p=pppseries::pick_rerun(w,r);
    CHECK((p.index==0)&&(p.why==Why::FullyObserved));
    //(a final made without the antenna file, in the cache now: from the
    //cache, even with no downloads; one made without its code biases: by
    //downloading, hourly, three times a session; never with no downloads)
    QVector<RerunDay> m{day("d",QDate(2026,11,20),pppjob::Tier::Final),day("e",QDate(2026,11,21),pppjob::Tier::Final)};
    m[0].missing={"the antenna file"};
    m[0].missing_in_cache=true;
    m[1].missing={"the satellites' code biases (BIA)"};
    p=pppseries::pick_rerun(m,r);
    CHECK((p.index==0)&&(p.why==Why::RepairFromCache));
    {
        pppseries::RerunRules c=r;
        c.cache_only=true;
        CHECK(pppseries::pick_rerun(m,c).index==0);
        m[0].repair_tries=1;
        m[0].last_repair_ms=r.now_ms-60000;
        CHECK(pppseries::pick_rerun(m,c).index<0);
    }
    p=pppseries::pick_rerun(m,r);
    CHECK((p.index==1)&&(p.why==Why::Repair));
    m[1].repair_tries=1;
    m[1].last_repair_ms=r.now_ms-60000;
    CHECK(pppseries::pick_rerun(m,r).index<0);
    m[1].last_repair_ms=r.now_ms-3600LL*1000;
    CHECK(pppseries::pick_rerun(m,r).index==1);
    m[1].repair_tries=3;
    m[0].repair_tries=3;
    CHECK(pppseries::pick_rerun(m,r).index<0);
    //(a lesser day made without something waits for its better tier, which
    //fetches it again; a day being written is never processed again)
    QVector<RerunDay> n{day("f",QDate(2026,12,6),pppjob::Tier::Nrt)};
    n[0].missing={"the satellites' code biases (BIA)"};
    CHECK(pppseries::pick_rerun(n,r).index<0);
    n[0].missing_in_cache=true;
    n[0].missing={"the antenna file"};
    CHECK(pppseries::pick_rerun(n,r).index==0);
    n[0].today=true;
    CHECK(pppseries::pick_rerun(n,r).index<0);
    //(an upgrade before a repair)
    QVector<RerunDay> both=m;
    both[0].repair_tries=0;
    both[0].last_repair_ms=0;
    both<<day("g",QDate(2026,12,1),pppjob::Tier::Rapid);
    both[2].found=pppjob::Tier::Final;
    CHECK(pppseries::pick_rerun(both,r).index==2);
    //(days whose 1 sigma is from before their own: processed again for it
    //after the repairs, one an hour of them all (the newest first), with the
    //cache only too, never one being written, three times a session)
    {
        QVector<RerunDay> s{day("h",QDate(2026,11,1),pppjob::Tier::Final),day("i",QDate(2026,11,2),pppjob::Tier::Final)};
        s[0].old_sigma=s[1].old_sigma=true;
        //(a final day is left alone: the user, 29 Dec 2026)
        CHECK(pppseries::pick_rerun(s,r).index<0);
        s[0].tier=s[1].tier=pppjob::Tier::Rapid;
        p=pppseries::pick_rerun(s,r);
        CHECK((p.index==1)&&(p.why==Why::NewSigma));
        CHECK(pppseries::why_text(p.why,p.tier)=="its 1 sigma is of an older kind: for the one gnss_ppp gives now");
        pppseries::RerunRules h=r;
        h.last_sigma_ms=r.now_ms-60000;
        CHECK(pppseries::pick_rerun(s,h).index<0);
        h.last_sigma_ms=r.now_ms-3600LL*1000;
        CHECK(pppseries::pick_rerun(s,h).index==1);
        h.cache_only=true;
        CHECK(pppseries::pick_rerun(s,h).why==Why::NewSigma);
        //(a repair first)
        QVector<RerunDay> rs=s;
        rs<<day("j",QDate(2026,10,1),pppjob::Tier::Final);
        rs[2].missing={"the satellites' code biases (BIA)"};
        p=pppseries::pick_rerun(rs,r);
        CHECK((p.index==2)&&(p.why==Why::Repair));
        //(three times a session; never a day being written)
        s[1].sigma_tries=3;
        CHECK(pppseries::pick_rerun(s,r).index==0);
        s[0].today=true;
        CHECK(pppseries::pick_rerun(s,r).index<0);
    }
    std::printf("the re-run rules: better tiers first, then the fully observed run, then repairs, then a day's own "
                "sigma (one an hour); held by the settings and Stop\n");
}

//the Result list's deletes, without a display (9 Dec 2026): which results
//a choice takes (the chosen ones, every one but the best, those on too
//little data) and what's left, the best of it first; the deleted results'
//products kept for the day in the settings (once each; one that doesn't
//say its set not at all), forgotten by Delete day...; the rule on what the
//automatic processing may run the day with after (a better tier, or the
//same tier's later run: never the same run, an earlier one, another
//centre's final of the same day, or one whose run can't be told); one on
//disk again not counted; and pick_rerun and pppauto::pick leaving a day
//held so, for every reason
static void test_deleted_rule()
{
    using pppdelete::DeletedRun;
    const QDate d(2026,12,8);
    //(the plan)
    {
        QVector<pppjob::DayResult> ranked(3);
        ranked[0].path="/r/RESULT_2026342_wum-nrt_20263410600.json";
        ranked[0].hours=8.3;
        ranked[1].path="/r/RESULT_2026342.json";
        ranked[1].hours=0.2;
        ranked[1].disk_best=true;
        ranked[2].path="/r/RESULT_2026342_wum-nrt_20263410000.json";
        ranked[2].hours=0.1;
        CHECK(pppdelete::all_but_best(ranked)==QStringList({ranked[1].path,ranked[2].path}));
        CHECK(pppdelete::too_short(ranked)==QStringList({ranked[1].path,ranked[2].path}));
        const pppdelete::ResultsPlan p=pppdelete::plan_results("/r",d,ranked,{ranked[1].path});
        CHECK((p.going.size()==1)&&(p.left.size()==2)&&!p.best_going&&p.disk_best_going);
        CHECK((p.left.size()==2)&&(p.left[0].path==ranked[0].path));
        //(the best going: the next takes its star; a path that isn't one of
        //the day's results left out)
        const pppdelete::ResultsPlan q=pppdelete::plan_results("/r",d,ranked,{ranked[0].path,"/r/not_a_result.json"});
        CHECK((q.going.size()==1)&&q.best_going&&!q.disk_best_going);
        CHECK((q.left.size()==2)&&(q.left[0].path==ranked[1].path));
    }
    //(remembered: the set and the orbit file, once; one that doesn't say its
    //set isn't)
    QSettings().remove("ppp_deleted");
    CHECK(pppdelete::deleted_runs(d).isEmpty());
    QVector<pppjob::DayResult> gone(3);
    gone[0].result.set="wum-nrt";
    gone[0].result.sp3="/c/2026/342/WUM0MGXNRT_20263420400_02D_05M_ORB.SP3";
    gone[1].result.set="wum-nrt";
    gone[1].result.sp3="/c/2026/341/WUM0MGXNRT_20263410600_02D_05M_ORB.SP3";
    pppdelete::remember_deleted(d,gone);
    pppdelete::remember_deleted(d,{gone[0]});
    const QVector<DeletedRun> runs=pppdelete::deleted_runs(d);
    CHECK(runs.size()==2);
    CHECK(QSettings().value("ppp_deleted/2026342").toStringList().size()==2);
    if(runs.size()==2)
    {
        CHECK((runs[0].set=="wum-nrt")&&(runs[0].sp3=="WUM0MGXNRT_20263420400_02D_05M_ORB.SP3"));
        std::printf("deleted results remembered: %s; %s\n",qPrintable(pppdelete::deleted_label(runs[0])),
                    qPrintable(pppdelete::deleted_label(runs[1])));
        CHECK(pppdelete::deleted_label(runs[0]).contains("04:00 UTC run"));
    }
    //(newer: the same tier's later run, or a better tier)
    CHECK(!pppdelete::beyond_deleted(runs,"wum-nrt","WUM0MGXNRT_20263420400_02D_05M_ORB.SP3"));
    CHECK(!pppdelete::beyond_deleted(runs,"wum-nrt","WUM0MGXNRT_20263420300_02D_05M_ORB.SP3"));
    CHECK(pppdelete::beyond_deleted(runs,"wum-nrt","/c/WUM0MGXNRT_20263420500_02D_05M_ORB.SP3"));
    CHECK(pppdelete::beyond_deleted(runs,"igs-ult","IGS0OPSULT_20263420600_02D_15M_ORB.SP3"));
    CHECK(pppdelete::beyond_deleted(runs,"wum-rap","WUM0MGXRAP_20263420000_01D_05M_ORB.SP3"));
    CHECK(pppdelete::beyond_deleted(runs,"wum-fin","WUM0MGXFIN_20263420000_01D_05M_ORB.SP3"));
    CHECK(!pppdelete::beyond_deleted(runs,"wum-nrt","no run in this name"));
    CHECK(pppdelete::beyond_deleted({},"wum-nrt","no run in this name"));
    const QVector<DeletedRun> fin{{"wum-fin","WUM0MGXFIN_20263420000_01D_05M_ORB.SP3"}};
    CHECK(!pppdelete::beyond_deleted(fin,"cod-fin","COD0MGXFIN_20263420000_01D_05M_ORB.SP3"));
    CHECK(!pppdelete::beyond_deleted(fin,"wum-rap","WUM0MGXRAP_20263430000_01D_05M_ORB.SP3"));
    const QVector<DeletedRun> rap{{"wum-rap","WUM0MGXRAP_20263420000_01D_05M_ORB.SP3"}};
    CHECK(!pppdelete::beyond_deleted(rap,"wum-nrt","WUM0MGXNRT_20263430600_02D_05M_ORB.SP3"));
    CHECK(!pppdelete::beyond_deleted(rap,"wum-rap","WUM0MGXRAP_20263420000_01D_05M_ORB.SP3"));
    CHECK(pppdelete::beyond_deleted(rap,"igs-fin","IGS0OPSFIN_20263420000_01D_15M_ORB.SP3"));
    //(one on disk again isn't counted)
    QVector<pppjob::DayResult> disk(1);
    disk[0].result=gone[1].result;
    const QVector<DeletedRun> still=pppdelete::still_deleted(runs,disk);
    CHECK((still.size()==1)&&still.value(0).sp3.contains("20263420400"));
    //(Delete day...: forgotten)
    pppdelete::forget_deleted(d);
    CHECK(pppdelete::deleted_runs(d).isEmpty());
    //(the automatic processing leaves a day held so, for every reason)
    {
        using pppseries::RerunDay;
        using pppseries::Why;
        pppseries::RerunRules r;
        QVector<RerunDay> s(2);
        for(int i=0;i<2;i++)
        {
            s[i].name=QString("day %1").arg(i);
            s[i].day=QDate(2026,12,1+i);
            s[i].processed=true;
            s[i].tier=pppjob::Tier::Nrt;
            s[i].found=pppjob::Tier::Final;
        }
        CHECK(pppseries::pick_rerun(s,r).index==1);
        s[1].deleted_hold=true;
        CHECK(pppseries::pick_rerun(s,r).index==0);
        s[0].deleted_hold=true;
        CHECK(pppseries::pick_rerun(s,r).index<0);
        //(a fully observed run, a repair, a day's own sigma: held too)
        s[0].found=s[1].found=pppjob::Tier::None;
        s[1].full_mark=true;
        s[1].fully_observed=false;
        s[0].tier=pppjob::Tier::Final;
        s[0].missing={"the satellites' code biases (BIA)"};
        s[0].missing_in_cache=true;
        CHECK(pppseries::pick_rerun(s,r).index<0);
        s[1].full_mark=false;
        s[1].old_sigma=true;
        CHECK(pppseries::pick_rerun(s,r).index<0);
        s[0].deleted_hold=s[1].deleted_hold=false;
        const pppseries::Rerun p=pppseries::pick_rerun(s,r);
        CHECK((p.index==0)&&(p.why==Why::RepairFromCache));
        QVector<pppauto::Day> a(1);
        a[0].name="x";
        a[0].day=QDate(2026,12,7);
        const QDateTime now(QDate(2026,12,8),QTime(0,10),QTimeZone::utc());
        CHECK(pppauto::pick(a,now)==0);
        a[0].deleted=true;
        CHECK(pppauto::pick(a,now)<0);
    }
    std::printf("the deleted results' rule: only a better tier or a later run of the same tier runs the day by itself; "
                "a day held so is passed over for every automatic reason\n");
}

// ----------------------------------------------------- the tab, end to end

#ifdef Q_OS_UNIX
//(a stand-in gnss_ppp: check answers the final set, or FAKE_PPP_CHECK's
//line when it's set; run writes the day's RESULT from
//FAKE_PPP_DIR/result_YYYYDDD.json, after SLOW seconds for the day
//FAKE_PPP_SLOW names; each call logged. For the day FAKE_PPP_UNCHANGED
//names, a run without --force keeps the day's result as gnss_ppp does when
//nothing has changed (9 Dec 2026: "@step kind=inputs ... unchanged=1", the
//result's time FAKE_PPP_WHEN); a run that computes says why
//(FAKE_PPP_WHY, %-encoded), then waits FAKE_PPP_PAUSE seconds; then prints
//the file FAKE_PPP_STEPS names, a run's @step lines)
static const char *kFake=
    "#!/bin/sh\n"
    "echo \"$*\" >> \"$FAKE_PPP_DIR/calls.log\"\n"
    "cmd=\"$1\"; shift\n"
    "case \"$cmd\" in\n"
    "  check) echo \"${FAKE_PPP_CHECK:-@check set=wum-fin run=WUM0MGXFIN_20263350000_01D_01D_ERP.ERP}\"; exit 0;;\n"
    "  run)\n"
    "    out=\"\"; obs=\"\"; force=0\n"
    "    while [ $# -gt 0 ]; do\n"
    "      case \"$1\" in --out) out=\"$2\"; shift;; --obs) obs=\"$2\"; shift;; --force) force=1;; esac\n"
    "      shift\n"
    "    done\n"
    "    yd=$(basename \"$obs\" | sed -n 's/.*_R_\\([0-9]\\{7\\}\\).*/\\1/p')\n"
    "    if [ -n \"$FAKE_PPP_UNCHANGED\" ] && [ \"$yd\" = \"$FAKE_PPP_UNCHANGED\" ] && [ $force = 0 ]; then\n"
    "      echo \"nothing has changed since the result of 8 Dec 2026 21:04 UTC (the same observations, products and options): kept, not computed again (--force to compute anyway)\"\n"
    "      echo \"@step kind=inputs state=ok unchanged=1 path=$out/RESULT_$yd.json when=$FAKE_PPP_WHEN note=nothing%20has%20changed\"\n"
    "      exit 0\n"
    "    fi\n"
    "    if [ -n \"$FAKE_PPP_WHY\" ]; then echo \"@step kind=inputs state=ok unchanged=0 note=$FAKE_PPP_WHY\"; fi\n"
    "    if [ -n \"$FAKE_PPP_PAUSE\" ]; then sleep \"$FAKE_PPP_PAUSE\"; fi\n"
    "    if [ \"$yd\" = \"$FAKE_PPP_SLOW\" ]; then sleep 30; fi\n"
    "    if [ -n \"$FAKE_PPP_STEPS\" ]; then cat \"$FAKE_PPP_STEPS\"; fi\n"
    "    src=\"$FAKE_PPP_DIR/result_$yd.json\"\n"
    "    [ -f \"$src\" ] || exit 1\n"
    "    mkdir -p \"$out\"\n"
    "    cp \"$src\" \"$out/RESULT_$yd.json\"\n"
    "    echo \"@step kind=write state=ok path=$out/RESULT_$yd.json\"\n"
    "    exit 0;;\n"
    "esac\n"
    "exit 1\n";

//(run the event loop until COND, or SECONDS pass; whether it came)
static bool wait_for(const std::function<bool()> &cond,double seconds)
{
    QElapsedTimer t;
    t.start();
    while(t.elapsed()<seconds*1000)
    {
        if(cond())return true;
        QApplication::processEvents(QEventLoop::AllEvents,50);
        QThread::msleep(20);
    }
    return cond();
}

static void pause_for(double seconds)
{
    wait_for([]{return false;},seconds);
}

static QString read_all(const QString &f)
{
    QFile x(f);
    return x.open(QIODevice::ReadOnly)?QString::fromUtf8(x.readAll()):QString();
}

//(a day's plain daily file: a header and an epoch a minute through the day)
static void day_file(const QString &dir,const QDate &d,const QDateTime &mtime)
{
    //(hourly epochs, the name's interval theirs: 24 h of data. At 30 s
    //they were 0.2 h, too little data to process since 8 Dec 2026)
    const QString f=dir+"/TEST00NZL_R_"+yyyyddd(d)+"0000_01D_60M_MO.rnx";
    QByteArray t="     3.05           OBSERVATION DATA    M (MIXED)           RINEX VERSION / TYPE\n"
                 "G    4 C1C L1C C5Q L5Q                                      SYS / # / OBS TYPES\n"
                 "                                                            END OF HEADER\n";
    for(int m=0;m<1440;m+=60)
        t+=QString("> %1 %2 %3 %4 %5  0.0000000  0  1\n").arg(d.year()).arg(d.month(),2,10,QChar('0'))
           .arg(d.day(),2,10,QChar('0')).arg(m/60,2,10,QChar('0')).arg(m%60,2,10,QChar('0')).toLatin1();
    write_file(f,t);
    QFile g(f);
    if(g.open(QIODevice::ReadWrite))
    {
        g.setFileTime(mtime,QFileDevice::FileModificationTime);
        g.close();
    }
}

//(a 30 s day file from FROM to TO (UTC), as the receiver writes one)
static void span_file(const QString &dir,const QDate &d,const QTime &from,const QTime &to)
{
    const QString f=dir+"/TEST00NZL_R_"+yyyyddd(d)+"0000_01D_30S_MO.rnx";
    QByteArray t="     3.05           OBSERVATION DATA    M (MIXED)           RINEX VERSION / TYPE\n"
                 "G    4 C1C L1C C5Q L5Q                                      SYS / # / OBS TYPES\n"
                 "                                                            END OF HEADER\n";
    for(int s=from.msecsSinceStartOfDay()/1000;s<to.msecsSinceStartOfDay()/1000;s+=30)
        t+=QString("> %1 %2 %3 %4 %5 %6.0000000  0  1\n").arg(d.year()).arg(d.month(),2,10,QChar('0'))
           .arg(d.day(),2,10,QChar('0')).arg(s/3600,2,10,QChar('0')).arg((s/60)%60,2,10,QChar('0'))
           .arg(s%60,2,10,QChar('0')).toLatin1();
    write_file(f,t);
}

struct Rig
{
    QString root,station,cache,results,fake;
};

static Rig rig(const QString &name)
{
    Rig r;
    r.root=tmp+"/"+name;
    r.station=r.root+"/station";
    r.cache=r.root+"/cache";
    r.results=r.cache+"/results";
    r.fake=r.root+"/fake";
    QDir().mkpath(r.station);
    QDir().mkpath(r.results);
    QDir().mkpath(r.fake);
    qputenv("FAKE_PPP_DIR",r.fake.toLocal8Bit());
    qputenv("FAKE_PPP_SLOW","none");
    qunsetenv("FAKE_PPP_CHECK");
    for(const char *v:{"FAKE_PPP_UNCHANGED","FAKE_PPP_WHEN","FAKE_PPP_WHY","FAKE_PPP_PAUSE","FAKE_PPP_STEPS"})qunsetenv(v);
    QSettings st;
    for(const char *g:{"ppp","ppp_check","ppp_auto","ppp_run","ppp_series","ppp_tab","ppp_deleted"})st.remove(g);
    st.setValue("ppp/station_same",false);
    st.setValue("ppp/station_dir",r.station);
    st.setValue("ppp/cache_dir",r.cache);
    st.setValue("ppp/set","auto");
    st.setValue("ppp/auto_upgrade",true);
    st.setValue("ppp/auto_process",false);
    return r;
}

static Fake at_point(const QDate &d,const QString &set)
{
    Fake f;
    f.day=d;
    f.set=set;
    geodesy::lla_to_ecef(kPoint[0],kPoint[1],kPoint[2],f.xyz[0],f.xyz[1],f.xyz[2]);
    return f;
}

//(the stand-in's calls of one kind, "run" or "check", in order)
static QStringList calls_of(const QString &text,const QString &what)
{
    QStringList v;
    for(const QString &l:text.split('\n',Qt::SkipEmptyParts))if(l.startsWith(what+" "))v<<l;
    return v;
}

static int count_of(const QString &text,const QString &what)
{
    return calls_of(text,what.trimmed()).size();
}

static void test_tab()
{
    //(the stand-in on the PATH, first: never a real gnss_ppp from a test)
    const QString bin=tmp+"/fake_bin";
    write_file(bin+"/gnss_ppp",kFake);
    QFile::setPermissions(bin+"/gnss_ppp",QFileDevice::ReadOwner|QFileDevice::WriteOwner|QFileDevice::ExeOwner);
    qputenv("PATH",(bin+":"+qEnvironmentVariable("PATH")).toLocal8Bit());
    const QString found=pppjob::find_program();
    CHECK(found==bin+"/gnss_ppp");
    if(found!=bin+"/gnss_ppp")
    {
        std::fprintf(stderr,"the stand-in gnss_ppp isn't the one found (%s): the tab's tests skipped\n",qPrintable(found));
        return;
    }
    const QString points_file=tmp+"/tab_points/points.json";
    QDir().mkpath(QFileInfo(points_file).absolutePath());
    SurveyPoints pts(nullptr,points_file);

    //1: a near-real-time day goes to the finals by itself, then a final
    //day made without the antenna file is mended from the cache; the Time
    //series follows, the newest first
    {
        const Rig r=rig("tab_upgrade");
        const QDate a(2026,12,1),b(2026,12,2);
        //(the older day's file the newer by its time: the order is the days')
        day_file(r.station,a,QDateTime(QDate(2026,12,7),QTime(0,0),QTimeZone::utc()));
        day_file(r.station,b,QDateTime(QDate(2026,12,3),QTime(0,0),QTimeZone::utc()));
        write_file(r.results+"/RESULT_"+yyyyddd(a)+".json",result_json(at_point(a,"wum-nrt")));
        write_file(r.fake+"/result_"+yyyyddd(a)+".json",result_json(at_point(a,"wum-fin")));
        Fake bad=at_point(b,"wum-fin");
        bad.degraded={"no antenna file"};
        write_file(r.results+"/RESULT_"+yyyyddd(b)+".json",result_json(bad));
        write_file(r.fake+"/result_"+yyyyddd(b)+".json",result_json(at_point(b,"wum-fin")));
        write_file(r.cache+"/antex/igs20.atx","an antenna file, fetched since\n");
        //(an earlier result kept beside a day's: not a row)
        write_file(r.results+"/RESULT_"+yyyyddd(a)+"_wum-nrt_20263300600.json",result_json(at_point(a,"wum-nrt")));
        PppTab tab(&pts);
        tab.resize(1366,700);
        tab.show();
        PppSeriesView *v=tab.series_view();
        CHECK(v->series().rows.size()==2);
        if(v->series().rows.size()==2)
        {
            CHECK(v->series().rows[0].in.day==b);
            CHECK(v->series().rows[1].in.day==a);
            CHECK(v->series().rows[1].provisional);
            CHECK(v->series().rows[0].provisional);
            CHECK(v->series().rows[0].provisional_why.value(0)=="made without the antenna file");
        }
        //(the look a few seconds after the start finds the finals; the day
        //is processed again; then the repair)
        const bool done=wait_for([&]
        {
            const pppjob::DayStatus x=pppjob::day_status(r.results,a),y=pppjob::day_status(r.results,b);
            return (x.result.set=="wum-fin")&&y.result.degraded.isEmpty()&&(y.state==pppjob::DayState::Processed);
        },40);
        CHECK(done);
        const QString calls=read_all(r.fake+"/calls.log");
        CHECK(count_of(calls,"check ")>=1);
        CHECK(count_of(calls,"run ")==2);
        //(the upgrade first, then the repair)
        const QStringList runs=calls_of(calls,"run");
        CHECK((runs.size()==2)&&runs[0].contains("_R_"+yyyyddd(a))&&runs[1].contains("_R_"+yyyyddd(b)));
        wait_for([&]{return (v->series().rows.size()==2)&&!v->series().rows[0].provisional&&!v->series().rows[1].provisional;},5);
        CHECK(v->series().rows.size()==2);
        if(v->series().rows.size()==2)
        {
            CHECK(!v->series().rows[0].provisional);
            CHECK(!v->series().rows[1].provisional);
            CHECK(v->series().rows[1].tier==pppjob::Tier::Final);
        }
        //(the earlier near-real-time result kept beside it)
        CHECK(QFileInfo::exists(r.results+"/RESULT_"+yyyyddd(a)+"_wum-nrt_20263300600.json"));
        CHECK(tab.show_page("time series"));
        CHECK(!tab.show_page("nothing"));
        std::printf("the tab: %s by itself, then the final day made without the antenna file mended from the cache\n",
                    "a near-real-time day to the finals");
    }
    //1b: Use only the cache: a final day made without the antenna file is
    //mended from the cache by itself once the file is where gnss_ppp looks
    //(its RESULT's extra.antex empty, as gnss_ppp writes it: until 8 Dec that
    //was taken as nowhere, and with no downloads the day was never mended);
    //a final day made without its ERP isn't processed again, as nothing is
    //downloaded (Settings, PPP says so)
    {
        const Rig r=rig("tab_cache_only");
        QSettings().setValue("ppp/cache_only",true);
        const QDate b(2026,12,2),c(2026,12,3);
        day_file(r.station,b,QDateTime(QDate(2026,12,4),QTime(0,0),QTimeZone::utc()));
        day_file(r.station,c,QDateTime(QDate(2026,12,5),QTime(0,0),QTimeZone::utc()));
        Fake bad=at_point(b,"wum-fin");
        bad.degraded={"no antenna file"};
        write_file(r.results+"/RESULT_"+yyyyddd(b)+".json",result_json(bad));
        write_file(r.fake+"/result_"+yyyyddd(b)+".json",result_json(at_point(b,"wum-fin")));
        Fake no_erp=at_point(c,"wum-fin");
        no_erp.erp=false;
        write_file(r.results+"/RESULT_"+yyyyddd(c)+".json",result_json(no_erp));
        write_file(r.fake+"/result_"+yyyyddd(c)+".json",result_json(at_point(c,"wum-fin")));
        write_file(r.cache+"/antex/igs20.atx","an antenna file, fetched since\n");
        PppTab tab(&pts);
        tab.reload_settings();
        const bool mended=wait_for([&]
        {
            const pppjob::DayStatus y=pppjob::day_status(r.results,b);
            return y.result.degraded.isEmpty()&&(y.state==pppjob::DayState::Processed);
        },20);
        CHECK(mended);
        pause_for(3);
        const QStringList runs=calls_of(read_all(r.fake+"/calls.log"),"run");
        CHECK(runs.size()==1);
        CHECK((runs.size()==1)&&runs[0].contains("_R_"+yyyyddd(b))&&runs[0].contains("--cache-only"));
        CHECK(pppjob::day_status(r.results,c).result.erp.isEmpty());
        QSettings().setValue("ppp/cache_only",false);
        std::printf("the tab, cache only: the final day made without the antenna file mended from the cache (%d run), "
                    "the one without its ERP left\n",(int)runs.size());
    }
    //2: a Stop holds what starts by itself: the day processed once it's
    //over is stopped, and neither it nor anything else starts again
    {
        const Rig r=rig("tab_stop");
        QSettings().setValue("ppp/auto_process",true);
        const QDate over=QDateTime::currentDateTimeUtc().date().addDays(-2);
        day_file(r.station,over,QDateTime::currentDateTimeUtc());
        write_file(r.fake+"/result_"+yyyyddd(over)+".json",result_json(at_point(over,"wum-nrt")));
        qputenv("FAKE_PPP_SLOW",yyyyddd(over).toLocal8Bit());
        PppTab tab(&pts);
        //(the settings read again: the day that's over starts at once)
        tab.reload_settings();
        CHECK(wait_for([&]{return count_of(read_all(r.fake+"/calls.log"),"run ")==1;},5));
        QPushButton *stop=nullptr;
        for(QPushButton *b:tab.findChildren<QPushButton*>())if(b->text()=="Stop")stop=b;
        CHECK(stop!=nullptr);
        if(!stop)return;
        CHECK(wait_for([&]{return stop->isEnabled();},3));
        //(an automatic run shows the Run column too, titled with its day)
        CHECK(tab.run_panel()&&!tab.run_panel()->isHidden()&&(tab.run_panel()->title()=="Automatic run: "+pppjob::day_name(over)));
        CHECK(tab.run_state_label()&&tab.run_state_label()->text().contains("Started by the app: its GPS day is over"));
        stop->click();
        //(it ends, and the hold is kept)
        CHECK(wait_for([&]{return !stop->isEnabled();},10));
        pause_for(1.5);
        CHECK(QSettings().value("ppp_auto/hold_until",0).toLongLong()>QDateTime::currentMSecsSinceEpoch()+3000000);
        //(nothing starts by itself: not the day again, at once or at the
        //look a few seconds after the start)
        tab.reload_settings();
        pause_for(7);
        CHECK(count_of(read_all(r.fake+"/calls.log"),"run ")==1);
        CHECK(pppjob::day_status(r.results,over).state==pppjob::DayState::NotYet);
        std::printf("the tab: a Stop holds the day processed by itself (until 8 December it started again within a minute)\n");
    }
    //3: the hold kept across a restart: a near-real-time day with the
    //finals out isn't processed again while it lasts
    {
        const Rig r=rig("tab_hold");
        QSettings().setValue("ppp_auto/hold_until",QDateTime::currentMSecsSinceEpoch()+3600000);
        const QDate a(2026,12,1);
        day_file(r.station,a,QDateTime::currentDateTimeUtc());
        write_file(r.results+"/RESULT_"+yyyyddd(a)+".json",result_json(at_point(a,"wum-nrt")));
        write_file(r.fake+"/result_"+yyyyddd(a)+".json",result_json(at_point(a,"wum-fin")));
        PppTab tab(&pts);
        tab.reload_settings();
        pause_for(8);
        const QString calls=read_all(r.fake+"/calls.log");
        CHECK(count_of(calls,"check ")>=1);
        CHECK(count_of(calls,"run ")==0);
        CHECK(pppjob::day_status(r.results,a).result.set=="wum-nrt");
        std::printf("the tab: the hold after a Stop kept across a restart (the finals found, not processed)\n");
    }
    //4: 200 final days, on another centre's final than the automatic
    //choice's first, some with a 1 sigma of the older kind, and one rapid
    //day: the start's look asks about the rapid one alone, and only it is
    //processed again (the user, 29 Dec 2026: "if i have hundreds of days
    //thats going to be a problem. surely it should only run them
    //automatically if its not final?")
    {
        const Rig r=rig("tab_finals_left");
        QSettings().remove("ppp_auto/hold_until");
        const QDate last=QDateTime::currentDateTimeUtc().date().addDays(-15);
        const int finals=200;
        for(int i=0;i<=finals;i++)
        {
            const QDate d=last.addDays(-i);
            day_file(r.station,d,QDateTime(d.addDays(1),QTime(0,0),QTimeZone::utc()));
            Fake f=at_point(d,(i==3)?"gfz-rap":"wum-fin");
            f.old_sigma=(i%2==0)&&(i!=3);
            write_file(r.results+"/RESULT_"+yyyyddd(d)+".json",result_json(f));
            write_file(r.fake+"/result_"+yyyyddd(d)+".json",result_json(at_point(d,"cod-fin")));
        }
        QElapsedTimer t;
        t.start();
        PppTab tab(&pts);
        tab.reload_settings();
        const double built=t.elapsed()/1000.0;
        CHECK(wait_for([&]{return pppjob::day_status(r.results,last.addDays(-3)).result.set=="cod-fin";},30));
        pause_for(4);
        const QString calls=read_all(r.fake+"/calls.log");
        const QStringList runs=calls_of(calls,"run"),checks=calls_of(calls,"check");
        CHECK((runs.size()==1)&&runs[0].contains("_R_"+yyyyddd(last.addDays(-3))));
        CHECK((checks.size()==1)&&checks[0].contains("_R_"+yyyyddd(last.addDays(-3))));
        CHECK(pppjob::day_status(r.results,last).result.set=="wum-fin");
        std::printf("the tab, %d final days and a rapid one (made in %.1f s): %d look, %d run, the rapid one's\n",finals,built,
                    (int)checks.size(),(int)runs.size());
    }
}
#endif


#ifdef Q_OS_UNIX
//the Result panel's list (8 Dec 2026): ALL of a day's results, the best
//marked by quality, not by how new it is. The user's case: a day still being
//written (today) with two near-real-time results, the 03:00 UTC run from
//before the NRT guard (1.1 h, all of it after the run's observed end: on
//predicted clocks) and the 04:00 run's cut one (0.2 h kept, 2.6 h left out);
//a past day whose only result is all predicted (flagged); a day with too
//little data (0.1 h: said in the Days list, not processed by itself, and
//Process says why); and the rule's order on its own (tier, hours, sigma)
static void test_results_list()
{
    const Rig r=rig("tab_results");
    {
        QSettings st;
        st.setValue("ppp/auto_upgrade",false);
        st.setValue("ppp/auto_process",true);
    }
    QSettings().remove("ppp_auto/hold_until");
    const QDate today=QDateTime::currentDateTimeUtc().addSecs(18).date();
    const QDate yday=today.addDays(-1),old_day=today.addDays(-3),thin=today.addDays(-2);
    //(today's file: 03:50 to 06:44 UTC, 2.9 h)
    span_file(r.station,today,QTime(3,50),QTime(6,44));
    auto off=[](const QDate &d,const QString &set,double e,double n,double sig_e,double sig_n,double sig_u)
    {
        Fake f;
        f.day=d;
        f.set=set;
        f.ar="float";
        geodesy::enu_to_ecef(e,n,0,kPoint[0],kPoint[1],kPoint[2],f.xyz[0],f.xyz[1],f.xyz[2]);
        f.sigma[0]=sig_e;
        f.sigma[1]=sig_n;
        f.sigma[2]=sig_u;
        f.epoch=QDateTime(d,QTime(5,0),QTimeZone::utc());
        return f;
    };
    //(the 04:00 run's: the guard cut it, 0.2 h kept; gnss_ppp's pick, the newer run)
    Fake cut=off(today,"wum-nrt",3.0,2.0,1.2,0.8,3.1);
    cut.sp3="WUM0MGXNRT_"+yyyyddd(yday)+"0400_02D_05M_ORB.SP3";
    cut.first=QDateTime(today,QTime(3,50),QTimeZone::utc());
    cut.last=QDateTime(today,QTime(4,0),QTimeZone::utc());
    cut.epochs=24;
    cut.nrt_until=QDateTime(today,QTime(4,0),QTimeZone::utc());
    cut.data_last=QDateTime(today,QTime(6,44),QTimeZone::utc());
    cut.nrt_left=2.6;
    cut.nrt_half=true;
    write_file(r.results+"/RESULT_"+yyyyddd(today)+".json",result_json(cut));
    //(the 03:00 run's, from before the guard: no extra.nrt; 1.1 h, all after
    //the run's observed 03:00)
    Fake pred=off(today,"wum-nrt",0.04,0.04,2.3,1.2,4.4);
    pred.sp3="WUM0MGXNRT_"+yyyyddd(yday)+"0300_02D_05M_ORB.SP3";
    pred.first=QDateTime(today,QTime(3,50),QTimeZone::utc());
    pred.last=QDateTime(today,QTime(4,56),QTimeZone::utc());
    pred.epochs=132;
    write_file(r.results+"/RESULT_"+yyyyddd(today)+"_wum-nrt_"+yyyyddd(yday)+"0300.json",result_json(pred));
    //(a past day whose only result is all predicted)
    span_file(r.station,old_day,QTime(3,50),QTime(23,0));
    Fake only=off(old_day,"wum-nrt",0.5,0.1,0.3,0.3,0.9);
    only.sp3="WUM0MGXNRT_"+yyyyddd(old_day.addDays(-1))+"0300_02D_05M_ORB.SP3";
    only.first=QDateTime(old_day,QTime(3,50),QTimeZone::utc());
    only.last=QDateTime(old_day,QTime(22,59,30),QTimeZone::utc());
    only.epochs=2299;
    write_file(r.results+"/RESULT_"+yyyyddd(old_day)+".json",result_json(only));
    //(too little data: 0.1 h, never processed)
    span_file(r.station,thin,QTime(10,0),QTime(10,6));

    //(the rule alone: predicted hours worked out from the run's start, as
    //gnss_ppp's guard: all of pred's 1.1 h; none of cut's. Since 9 Dec the
    //1.1 h is best: the user's day 342, where the 0.2 h was 3.6 m out and the
    //1.1 h agreed with a later run's 2.2 h to 6 cm. All of pred is on
    //predicted products, to 1.9 h past the run's observed end: past the
    //default window (1 h, Settings, PPP), so "all"; a 3 h window holds it,
    //and it is then one with some predicted hours)
    {
        const QVector<pppjob::DayResult> v=pppjob::day_results(r.results,today,30);
        CHECK(v.size()==2);
        if(v.size()==2)
        {
            CHECK(v[0].all_predicted&&v[0].worked_out);
            CHECK(std::fabs(v[0].predicted-1.1)<1e-9);
            CHECK(std::fabs(v[0].past_end-(1+56/60.0))<1e-9);
            CHECK(!pppjob::result_too_short(v[0]));
            CHECK(v[1].path.endsWith("RESULT_"+yyyyddd(today)+".json"));
            CHECK(v[1].predicted==0);
            CHECK(!v[1].all_predicted);
            CHECK(std::fabs(v[1].hours-0.2)<1e-9);
            CHECK(pppjob::result_too_short(v[1]));
            const QString t=pppjob::day_result_data(v[0]);
            std::printf("  past the default 1 h window: %s\n",qPrintable(t));
            CHECK(t.contains("ALL on predicted products, to 1.9 h past the run's observed end (Settings uses up to 1 h)"));
        }
        const QVector<pppjob::DayResult> v3=pppjob::day_results(r.results,today,30,3.0);
        CHECK((v3.size()==2)&&!v3[0].all_predicted&&v3[0].worked_out&&(std::fabs(v3[0].predicted-1.1)<1e-9));
        if(v3.size()==2)
        {
            const QString t=pppjob::day_result_data(v3[0]);
            std::printf("  inside a 3 h window: %s\n",qPrintable(t));
            CHECK(t.contains("1.1 h on predicted products (up to 1.9 h past the run's observed end; worked out from the run's start)"
                             ": less sure (over a third of the data)"));
            CHECK(!t.contains("ALL")&&v3[0].less_sure);
        }
        const QVector<pppjob::DayResult> v0=pppjob::day_results(r.results,today,30,0.0);
        CHECK((v0.size()==2)&&v0[0].all_predicted);
    }
    //(a run's own account from 8 Dec 2026: the 04:00 run with its 1 h
    //window used 0.2 h observed and 1.0 h predicted, the last epoch 1.0 h
    //past its observed end; the 1.7 h after left out)
    {
        Fake w=off(today.addDays(-30),"wum-nrt",0.01,0.01,0.02,0.02,0.05);
        w.sp3="WUM0MGXNRT_"+yyyyddd(today.addDays(-31))+"0400_02D_05M_ORB.SP3";
        w.first=QDateTime(today.addDays(-30),QTime(3,50),QTimeZone::utc());
        w.last=QDateTime(today.addDays(-30),QTime(5,0),QTimeZone::utc());
        w.epochs=140;
        w.nrt_until=QDateTime(today.addDays(-30),QTime(4,0),QTimeZone::utc());
        w.data_last=QDateTime(today.addDays(-30),QTime(6,44),QTimeZone::utc());
        w.nrt_window=1.0;
        w.nrt_pred=1.0;
        w.nrt_past=1.0;
        w.nrt_left=1.73;
        const QString f=r.results+"/RESULT_"+yyyyddd(today.addDays(-30))+".json";
        write_file(f,result_json(w));
        const QVector<pppjob::DayResult> v=pppjob::day_results(r.results,today.addDays(-30),30);
        CHECK(v.size()==1);
        if(v.size()==1)
        {
            CHECK((v[0].result.nrt_window_hours==1.0)&&!v[0].all_predicted&&!v[0].worked_out&&
                  (std::fabs(v[0].predicted-1.0)<1e-9));
            const QString t=pppjob::day_result_data(v[0]);
            std::printf("  the run's own account: %s\n",qPrintable(t));
            CHECK(t.contains("(1.7 h left out: over 1 h past the run's observed 04:00 UTC) · 1.0 h on predicted products "
                             "(up to 1.0 h past the run's observed end): less sure (over a third of the data)"));
            CHECK(v[0].less_sure);
            //(local time chosen too: in brackets after the UTC time, its
            //zone said; 04:00 UTC is 17:00 in New Zealand's summer)
            TimeShown::set_local_zone(QTimeZone("Pacific/Auckland"));
            TimeShown::set_local_too(true);
            const QString lt=pppjob::day_result_data(v[0]);
            std::printf("  with local time: %s\n",qPrintable(lt));
            CHECK(lt.contains("past the run's observed 04:00 UTC (17:00 NZDT))")||
                  lt.contains("past the run's observed 04:00 UTC (16:00 NZST))"));
            CHECK(timescan::breaks(lt,{"NZDT","NZST","UTC+13","UTC+12"}).isEmpty());
            TimeShown::set_local_too(false);
            TimeShown::set_local_zone(QTimeZone());
        }
        QFile::remove(f);
    }

    const QString points_file=tmp+"/tab_results_points/points.json";
    QDir().mkpath(QFileInfo(points_file).absolutePath());
    SurveyPoints pts(nullptr,points_file);
    {
        SurveyPoint ref;
        ref.name="Roof RTK";
        ref.datum="ITRF2020";
        ref.lat=kPoint[0];
        ref.lon=kPoint[1];
        ref.h=kPoint[2];
        ref.utc=QDateTime(today,QTime(5,0),QTimeZone::utc()).toString(Qt::ISODate);
        ref.epoch=ref.utc;
        ref.mode=4;
        const int row=pts.add(ref);
        pts.set_reference(pts.list().value(row).id);
    }
    PppTab tab(&pts);
    tab.resize(1920,1080);
    tab.show();
    QApplication::processEvents();
    QListWidget *days=nullptr;
    for(QListWidget *l:tab.findChildren<QListWidget*>())
        if(l->objectName()!="ppp_results_list"&&(l->count()==3))days=l;
    QListWidget *list=tab.findChild<QListWidget*>("ppp_results_list");
    QToolButton *title=tab.findChild<QToolButton*>("ppp_results_title");
    QLabel *note=tab.findChild<QLabel*>("ppp_day_note");
    QLabel *earlier=nullptr;
    CHECK(days&&list&&title&&note);
    if(!days||!list||!title||!note)return;
    auto row_of=[&](const QDate &d)
    {
        for(int i=0;i<days->count();i++)
            if(days->item(i)->text().contains(QString("day %1").arg(d.dayOfYear())))return i;
        return -1;
    };
    //(the too-little day in the Days list)
    const int thin_row=row_of(thin);
    CHECK(thin_row>=0);
    if(thin_row>=0)
    {
        std::printf("  Days list: %s\n",qPrintable(days->item(thin_row)->text().replace('\n'," | ")));
        CHECK(days->item(thin_row)->text().contains("too little data: 0.1 h"));
    }
    //(today: both listed, the 1.1 h one best, provisional, the 0.2 h one
    //marked too little, and the note)
    days->setCurrentRow(row_of(today));
    QApplication::processEvents();
    //(the day UTC's, with its GPS day: "Results for Wed 9 Dec 2026 UTC (GPS
    //day 343)", the user's 9 Dec complaint)
    CHECK(title->text()=="Results for "+pppjob::day_name(today));
    CHECK(title->text().contains(QString(" UTC (GPS day %1)").arg(today.dayOfYear())));
    CHECK(list->count()==2);
    for(int i=0;i<list->count();i++)std::printf("  result %d: %s\n",i,qPrintable(list->item(i)->text().replace('\n'," | ")));
    if(list->count()==2)
    {
        CHECK(list->item(0)->text().startsWith("★ Best so far (the day"));
        CHECK(list->item(0)->text().contains("03:00 UTC run"));
        CHECK(list->item(0)->text().contains("1.1 h used, ")&&list->item(0)->text().contains(" UTC · ALL on predicted products"));
        //(its run (yesterday's 03:00) said with what it covers, UTC: observed until today's 03:00)
        CHECK(list->item(0)->text().contains("03:00 UTC run (observed until "+today.toString("d MMM")+" 03:00 UTC)"));
        CHECK(list->item(0)->text().contains("float, σ E 2.30 m, N 1.20 m, U 4.40 m"));
        CHECK(list->item(0)->text().contains("from Roof RTK"));
        CHECK(!list->item(0)->text().contains("too little data"));
        CHECK(list->item(1)->text().contains("04:00 UTC run"));
        CHECK(list->item(1)->text().contains("0.2 h used, ")&&list->item(1)->text().contains(" UTC (2.6 h left out"));
        CHECK(list->item(1)->text().contains("none on predicted products"));
        CHECK(list->item(1)->text().contains("too little data for PPP to settle (under 0.5 h)"));
        CHECK(list->currentRow()==0);
    }
    CHECK(note->isVisible());
    CHECK(note->text().contains("still being written"));
    CHECK(note->text().contains("Preliminary products lag a few hours"));
    CHECK(note->text().contains("These results aren't the day's answer yet"));
    CHECK(note->text().contains("processed again automatically once its GPS day is over"));
    CHECK(list->toolTip().contains("most hours of data"));
    //(choosing the other shows it, and says it isn't the best)
    for(QLabel *l:tab.findChildren<QLabel*>())if(l->text().contains("Show the day's best result"))earlier=l;
    CHECK(!earlier||!earlier->isVisible());
    list->setCurrentRow(1);
    QApplication::processEvents();
    for(QLabel *l:tab.findChildren<QLabel*>())if(l->text().contains("Show the day's best result"))earlier=l;
    CHECK(earlier&&earlier->isVisible()&&earlier->text().contains("isn't the day's best"));
    const QString shot=qEnvironmentVariable("PPP_RESULTS_SHOT");
    list->setCurrentRow(0);
    QApplication::processEvents();
    if(!shot.isEmpty())
    {
        CHECK(tab.grab().save(shot));
        std::printf("  screenshot: %s\n",qPrintable(shot));
    }
    //(the past day's only result, all predicted: best, and the note says it's
    //less sure)
    days->setCurrentRow(row_of(old_day));
    QApplication::processEvents();
    CHECK(list->count()==1);
    if(list->count()==1)CHECK(list->item(0)->text().startsWith("★ Best: "));
    CHECK(note->text().contains("Its best result is all on a preliminary run's predicted part"));
    //(the too-little day: Process says why, and nothing runs, by itself or asked)
    days->setCurrentRow(thin_row);
    QApplication::processEvents();
    QPushButton *process=nullptr;
    for(QPushButton *b:tab.findChildren<QPushButton*>())if(b->text().startsWith("Process "))process=b;
    CHECK(process!=nullptr);
    if(process)
    {
        process->click();
        QApplication::processEvents();
        CHECK(note->isVisible()&&note->text().contains("too little data to process: 0.1 h"));
    }
    if(QFile::exists(shot))
    {
        QString s2=shot;
        s2.replace(".png","_too_little.png");
        tab.grab().save(s2);
    }
    //(auto-process is on and the thin day is over with no result: it isn't
    //run by itself either)
    tab.reload_settings();
    pause_for(2);
    CHECK(count_of(read_all(r.fake+"/calls.log"),"run ")==0);
    //(the order on its own: a rapid above near-real-time with more hours;
    //then more hours; then the smaller sigma; gnss_ppp's pick doesn't matter)
    {
        const QDate d=today.addDays(-20);
        Fake a=off(d,"wum-nrt",0,0,0.01,0.01,0.02);
        a.epochs=2000;
        a.sp3="WUM0MGXNRT_"+yyyyddd(d)+"0000_02D_05M_ORB.SP3";
        Fake b=a;
        b.epochs=2800;
        b.sp3="WUM0MGXNRT_"+yyyyddd(d)+"0600_02D_05M_ORB.SP3";
        Fake c=off(d,"wum-rap",0,0,0.02,0.02,0.05);
        c.epochs=1000;
        Fake e=b;
        e.sigma[0]=0.005;
        e.sp3="WUM0MGXNRT_"+yyyyddd(d)+"1200_02D_05M_ORB.SP3";
        write_file(r.results+"/RESULT_"+yyyyddd(d)+".json",result_json(a));
        write_file(r.results+"/RESULT_"+yyyyddd(d)+"_wum-nrt_"+yyyyddd(d)+"0600.json",result_json(b));
        write_file(r.results+"/RESULT_"+yyyyddd(d)+"_wum-rap_"+yyyyddd(d)+"0000.json",result_json(c));
        write_file(r.results+"/RESULT_"+yyyyddd(d)+"_wum-nrt_"+yyyyddd(d)+"1200.json",result_json(e));
        const QVector<pppjob::DayResult> v=pppjob::day_results(r.results,d,30);
        CHECK(v.size()==4);
        if(v.size()==4)
        {
            CHECK(v[0].result.set=="wum-rap");
            CHECK(v[1].path.contains("1200"));
            CHECK(v[2].path.contains("0600"));
            CHECK(v[3].disk_best);
        }
    }
    std::printf("the Result panel: all of a day's results listed, the best by quality (the 03:00 run's 1.1 h over "
                "the cut 04:00 run's 0.2 h, marked too little), the being-written note, an all-predicted only result flagged, "
                "too little data said and not run\n");
}
#endif

#ifdef Q_OS_UNIX
//the Days page's result panel in the default datum (Settings, Map), as the
//map, the Points tab and the status bar: NZGD2000, WGS84 now and UTM, each
//checked against the framework's own conversion (MapDatum::place); the panel
//following a change of default; the reference compared in one frame at one
//epoch; Save as survey point keeping the default's datum and epoch, and the
//map putting the saved point back where the panel shows it. Settings from
//before 8 Dec 2026 (the Datums page's ticks: NZGD2000 alone) load and are
//left unread: ITRF2020 is shown too
static void test_tab_datum(const QString &model_root)
{
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(model_root,err));
    gnss::DeformationModel lib;
    std::string lerr;
    CHECK(lib.load(model_root.toStdString(),lerr));
    const double today=MapDatum::mjd_of(QDateTime(QDate(2026,12,8),QTime(12,0),QTimeZone::utc()));
    md->set_display(MapDatum::ShowNzgd2000,today);
    const Rig r=rig("tab_datum");
    {
        QSettings st;
        st.setValue("ppp/auto_upgrade",false);
        st.setValue("datums/show_itrf2020",false);
        st.setValue("datums/show_nzgd2000",true);
    }
    //(a day at the point: its ITRF2020 at its noon, the run's own NZGD2000
    //the point and NZVD2016 its height less 34 m)
    const QDate day(2026,12,3);
    day_file(r.station,day,QDateTime(QDate(2026,12,4),QTime(0,0),QTimeZone::utc()));
    Fake f=at_point(day,"wum-fin");
    f.epoch=QDateTime(day,QTime(12,0),QTimeZone::utc());
    itrf_of(lib,f.epoch,0,0,0,f.xyz,f.nz_llh);
    f.nz=true;
    f.geoid=34.0;
    write_file(r.results+"/RESULT_"+yyyyddd(day)+".json",result_json(f));
    double lat=0,lon=0,h=0;
    geodesy::ecef_to_lla(f.xyz[0],f.xyz[1],f.xyz[2],lat,lon,h);
    const double mjd=MapDatum::mjd_of(f.epoch);
    //(the reference: 0.100 m north of the point and 0.050 m below, in
    //NZGD2000, marked a year before)
    const QString points_file=tmp+"/tab_datum_points/points.json";
    QDir().mkpath(QFileInfo(points_file).absolutePath());
    SurveyPoints pts(nullptr,points_file);
    {
        SurveyPoint ref;
        ref.name="REF";
        ref.datum="NZGD2000";
        double x=0,y=0,z=0;
        geodesy::enu_to_ecef(0,0.1,-0.05,kPoint[0],kPoint[1],kPoint[2],x,y,z);
        geodesy::ecef_to_lla(x,y,z,ref.lat,ref.lon,ref.h);
        ref.utc="2025-12-03T00:00:00Z";
        ref.epoch=ref.utc;
        ref.mode=7;
        const int row=pts.add(ref);
        pts.set_reference(pts.list().value(row).id);
    }
    PppTab tab(&pts);
    tab.resize(1920,1080);
    tab.show();
    QApplication::processEvents();
    auto label=[&](const char *name)->QString
    {
        QLabel *l=tab.findChild<QLabel*>(name);
        CHECK(l);
        return l?l->text():QString();
    };
    auto deg=[](double v){return QString::fromUtf8("%1°").arg(v,0,'f',9);};
    //(ITRF2020 at its epoch: always, the old ticks notwithstanding)
    QLabel *ih=tab.findChild<QLabel*>("ppp_itrf_head");
    CHECK(ih&&ih->isVisible());
    //(its epoch, UTC; what it is, the middle of the data, in its tooltip
    //(10 Dec 2026: "(the middle of the data)" after it wrapped mid-phrase in
    //the user's table); until 9 Dec 2026 "ITRF2020, 3 Dec 2026 12:00 UTC")
    CHECK(timescan::plain(label("ppp_itrf_head"))=="ITRF2020 at\n3 Dec 2026 12:00 UTC");
    CHECK(ih&&ih->toolTip().startsWith("The time this position is at: the middle of the data, the mean time of the "
                                       "epochs used (3 Dec 2026 12:00:00 UTC, ")&&
          ih->toolTip().contains("move with the plate"));
    CHECK(ih&&(ih->cursor().shape()==Qt::WhatsThisCursor));
    //(local time chosen too (Settings, Map): in brackets after the UTC
    //time, its zone said; then UTC alone again)
    TimeShown::set_local_zone(QTimeZone("Pacific/Auckland"));
    TimeShown::set_local_too(true);
    QApplication::processEvents();
    CHECK(timescan::plain(label("ppp_itrf_head"))=="ITRF2020 at\n3 Dec 2026 12:00 UTC (4 Dec 01:00 NZDT)");
    TimeShown::set_local_too(false);
    TimeShown::set_local_zone(QTimeZone());
    QApplication::processEvents();
    CHECK(timescan::plain(label("ppp_itrf_head"))=="ITRF2020 at\n3 Dec 2026 12:00 UTC");
    CHECK(label("ppp_itrf_lat")==deg(lat));
    CHECK(label("ppp_itrf_lon")==deg(lon));
    const MapDatum::Display utm=MapDatum::display_of("utm");
    CHECK(MapDatum::grid_display(utm));
    struct Case {MapDatum::Display d;QString datum;bool today;};
    const Case cases[]={{MapDatum::ShowNzgd2000,"NZGD2000",false},{MapDatum::ShowWgs84Today,"WGS84",true},
                        {utm,"WGS84",true},{MapDatum::ShowNzgd2000,"NZGD2000",false}};
    for(const Case &c:cases)
    {
        //(a change of default: the panel follows, through MapDatum::changed)
        md->set_display(c.d,today);
        QApplication::processEvents();
        const MapDatum::Placed pl=md->place(MapDatum::Itrf2020,lat,lon,h,mjd,c.d);
        CHECK(pl.in_datum);
        double e=0,n=0;
        QString zone;
        const bool grid=MapDatum::grid_xy(c.d,pl.lat,pl.lon,e,n,&zone);
        CHECK(grid==(c.d==utm));
        if(c.d==MapDatum::ShowNzgd2000)
        {
            //(NZGD2000: the point itself, epoch-free)
            NEAR(pl.lat,kPoint[0],1e-9);
            NEAR(pl.lon,kPoint[1],1e-9);
            NEAR(pl.h,kPoint[2],1e-4);
            CHECK(label("ppp_default_head")=="NZGD2000, no epoch");
        }
        else if(c.d==utm)
        {
            CHECK(zone=="60S");
            CHECK(label("ppp_default_head")==QString("WGS84 now (as ITRF2020 at 8 Dec 2026 UTC), UTM zone 60S"));
            CHECK(label("ppp_lat_name")=="Latitude / northing");
        }
        else CHECK(label("ppp_default_head")==md->display_name(c.d));
        if(grid)
        {
            CHECK(label("ppp_default_lat")==QString("N %1 m").arg(n,0,'f',3));
            CHECK(label("ppp_default_lon")==QString("E %1 m").arg(e,0,'f',3));
        }
        else
        {
            CHECK(label("ppp_default_lat")==deg(pl.lat));
            CHECK(label("ppp_default_lon")==deg(pl.lon));
            CHECK(label("ppp_lat_name")=="Latitude");
        }
        CHECK(label("ppp_default_height")==QString("%1 m").arg(pl.h,0,'f',4));
        //(the tab as it looks, when asked: GNSS_TEST_SHOTS a folder)
        const QString shots=qEnvironmentVariable("GNSS_TEST_SHOTS");
        if(!shots.isEmpty())
        {
            QDir().mkpath(shots);
            tab.grab().save(shots+"/ppp_tab_"+MapDatum::display_key(c.d)+".png");
        }
        //(above sea level: NZVD2016 in every default (the GUI's one system),
        //here the run's, the GUI having no geoid loaded)
        CHECK(label("ppp_default_msl")=="17.0000 m (NZVD2016)");
        //(WGS84 now isn't the day's ITRF2020: the plate moved it 5 days on,
        //2 cm and 3 cm a year in the small model)
        if(c.today)
        {
            double de=0,dn=0,du=0;
            {
                double x=0,y=0,z=0;
                geodesy::lla_to_ecef(pl.lat,pl.lon,pl.h,x,y,z);
                geodesy::ecef_to_enu(x,y,z,lat,lon,h,de,dn,du);
            }
            NEAR(de,0.02*5/365.25,2e-4);
            NEAR(dn,0.03*5/365.25,2e-4);
        }
        //(the reference compared where the map compares, one frame at one
        //epoch: 0.1 m south and 0.05 m above it whatever the default)
        const pppseries::RefOffset o=pppseries::compare_reference(pppseries::day_row(parsed(f),*md),pts.list().value(0),*md);
        CHECK(o.ok);
        NEAR(o.east,0.0,2e-4);
        NEAR(o.north,-0.1,2e-4);
        NEAR(o.up,0.05,2e-4);
        CHECK(o.datum==md->display_name(md->comparison()));
        CHECK(label("ppp_reference").contains("E +0.000 m, N -0.100 m, U +0.050 m"));
        CHECK(label("ppp_reference").contains(" in "+o.datum));
        QLabel *rl=tab.findChild<QLabel*>("ppp_reference");
        CHECK(rl&&rl->toolTip().contains("Compared in "+o.datum+": one frame at one epoch"));
        //(the reference's own datum only in the tooltip, as where it's
        //stored: until 8 Dec "REF (NZGD2000): ... in WGS84 now" with WGS84
        //the default; and the step that works out NZGD2000 says what it does,
        //"Datum and height" since 9 Dec, its line the default it is shown in)
        CHECK(rl&&rl->toolTip().startsWith("REF is stored in NZGD2000;"));
        CHECK(label("ppp_reference").startsWith("REF: the result is"));
        if(c.datum!="NZGD2000")CHECK(!label("ppp_reference").contains("NZGD2000"));
        {
            bool step=false,old_step=false;
            for(QLabel *l:tab.findChildren<QLabel*>())
            {
                step=step||(l->text()=="Datum and height");
                old_step=old_step||(l->text()=="NZGD2000");
            }
            CHECK(step&&((c.datum=="NZGD2000")||!old_step));
        }
        //(Save as survey point: the default's datum and epoch; the map puts
        //it back where the panel shows it)
        QPushButton *save=tab.findChild<QPushButton*>("ppp_save_point");
        CHECK(save&&save->isEnabled());
        if(!save)continue;
        const int before=pts.list().size();
        save->click();
        QApplication::processEvents();
        CHECK(pts.list().size()==before+1);
        const SurveyPoint sp=pts.list().value(pts.list().size()-1);
        CHECK(sp.datum==c.datum);
        //(its name says its day is UTC's: "PPP 3 Dec 2026 UTC" (until 9 Dec
        //2026 afternoon "PPP 3 Dec 2026"))
        CHECK(sp.name.startsWith("PPP ")&&sp.name.endsWith(" UTC"));
        const QDateTime want=c.today?QDateTime(QDate(2026,12,8),QTime(12,0),QTimeZone::utc()):f.epoch;
        CHECK(QDateTime::fromString(sp.epoch,Qt::ISODate)==want);
        CHECK(QDateTime::fromString(sp.utc,Qt::ISODate)==f.epoch);
        const MapDatum::Placed back=md->place(sp,c.d);
        CHECK(back.in_datum);
        NEAR(back.lat,pl.lat,1e-9);
        NEAR(back.lon,pl.lon,1e-9);
        NEAR(back.h,pl.h,1e-4);
        if(c.datum=="NZGD2000")
        {
            NEAR(sp.h_msl,17.0,1e-4);
            CHECK(sp.height_system=="nzvd2016");
        }
        else CHECK(!std::isfinite(sp.h_msl));
        std::printf("the tab in %s: %s / %s, %s; saved in %s at %s\n",qPrintable(md->display_name(c.d)),
                    qPrintable(label("ppp_default_lat")),qPrintable(label("ppp_default_lon")),
                    qPrintable(label("ppp_default_msl")),qPrintable(sp.datum),qPrintable(sp.epoch));
    }
    md->set_display(MapDatum::ShowNzgd2000,today);
}

//(the Delete day... dialog, once Delete day... has opened it: F run on it
//from the dialog's own event loop, as a user would; false if none came)
static bool on_delete_dialog(const std::function<void(DeleteDaysDialog*)> &f,bool *seen)
{
    *seen=false;
    QTimer *t=new QTimer;
    QElapsedTimer age;
    age.start();
    QObject::connect(t,&QTimer::timeout,[t,f,seen,age]
    {
        for(QWidget *w:QApplication::topLevelWidgets())
        {
            DeleteDaysDialog *d=qobject_cast<DeleteDaysDialog*>(w);
            if(!d||!d->isVisible())continue;
            t->stop();
            t->deleteLater();
            *seen=true;
            f(d);
            return;
        }
        if(age.elapsed()>5000)
        {
            t->stop();
            t->deleteLater();
        }
    });
    t->start(20);
    return true;
}

//(the files in the scratch trash (XDG_DATA_HOME/Trash/files) by name)
static QStringList trashed()
{
    return QDir(tmp+"/Trash/files").entryList(QDir::Files|QDir::Dirs|QDir::NoDotAndDotDot);
}

//Delete day... on the Days list: a past day's observations (and the .part1
//the receiver kept), results (and an earlier one) and products go to the
//trash (the scratch XDG_DATA_HOME's), the cache's antex stays, the list
//updates and the selection moves to the next day, the map's marker of its
//result goes; the dialog's listing and sizes; results alone (the file
//stays, the day back to not yet); today's file protected (its box disabled,
//why in the tooltip) while its result can go; several days at once
static void test_delete_days()
{
    const Rig r=rig("tab_delete");
    const QDate today=QDateTime::currentDateTimeUtc().addSecs(18).date();
    const QDate a=today.addDays(-10),b=today.addDays(-11),c=today.addDays(-12);
    const QDateTime old=QDateTime::currentDateTimeUtc().addDays(-2);
    //(newest first by the files' times: today, a, b, c)
    day_file(r.station,a,old);
    day_file(r.station,b,old.addSecs(-3600));
    day_file(r.station,c,old.addSecs(-7200));
    span_file(r.station,today,QTime(0,0),QTime(1,0));
    const QString a_file="TEST00NZL_R_"+yyyyddd(a)+"0000_01D_60M_MO.rnx";
    const QString b_file="TEST00NZL_R_"+yyyyddd(b)+"0000_01D_60M_MO.rnx";
    const QString t_file="TEST00NZL_R_"+yyyyddd(today)+"0000_01D_30S_MO.rnx";
    write_file(r.station+"/"+a_file+".part1",QByteArray(1000,'x'));
    {
        //(kept by an earlier run of the receiver: not written to since)
        QFile g(r.station+"/"+a_file+".part1");
        if(g.open(QIODevice::ReadWrite))
        {
            g.setFileTime(old,QFileDevice::FileModificationTime);
            g.close();
        }
    }
    for(const QDate &d:{a,b,c,today})
    {
        write_file(r.results+"/RESULT_"+yyyyddd(d)+".json",result_json(at_point(d,"wum-fin")));
        write_file(pppdelete::products_dir(r.cache,d)+"/WUM0MGXFIN_"+yyyyddd(d)+"0000_01D_30S_CLK.CLK",QByteArray(5000,'c'));
        write_file(pppdelete::products_dir(r.cache,d)+"/sub/marker",QByteArray(100,'m'));
    }
    write_file(r.results+"/RESULT_"+yyyyddd(a)+"_wum-nrt_"+yyyyddd(a)+"0600.json",result_json(at_point(a,"wum-nrt")));
    write_file(r.cache+"/antex/igs20.atx","an antenna file\n");
    const QStringList trash_before=trashed();

    const QString points_file=tmp+"/tab_delete_points/points.json";
    QDir().mkpath(QFileInfo(points_file).absolutePath());
    SurveyPoints pts(nullptr,points_file);
    PppTab tab(&pts);
    int map_gone=0;
    QObject::connect(&tab,&PppTab::map_result_deleted,[&map_gone]{map_gone++;});
    tab.resize(1366,700);
    tab.show();
    QApplication::processEvents();
    QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
    CHECK(days&&tab.delete_action());
    if(!days||!tab.delete_action())return;
    CHECK(days->selectionMode()==QAbstractItemView::ExtendedSelection);
    CHECK(days->count()==4);
    auto row_of=[&](const QDate &d)
    {
        for(int i=0;i<days->count();i++)if(days->item(i)->text().contains(d.toString("ddd d MMM yyyy")))return i;
        return -1;
    };
    auto current_is=[&](const QDate &d){return days->currentRow()>=0&&days->currentRow()==row_of(d);};

    //1: a past day, all three kinds, by the Delete key; its result on the
    //map first
    {
        days->setCurrentRow(row_of(a));
        QApplication::processEvents();
        QPushButton *map=nullptr;
        for(QPushButton *p:tab.findChildren<QPushButton*>())if(p->text()=="Show on map")map=p;
        CHECK(map&&map->isEnabled());
        if(map)map->click();
        const qint64 a_bytes=QFileInfo(r.station+"/"+a_file).size();
        const qint64 obs_bytes=a_bytes+1000;
        const qint64 res_bytes=QFileInfo(r.results+"/RESULT_"+yyyyddd(a)+".json").size()+
                               QFileInfo(r.results+"/RESULT_"+yyyyddd(a)+"_wum-nrt_"+yyyyddd(a)+"0600.json").size();
        bool seen=false;
        QString listing,obs_text,res_text,prod_text;
        bool all_on=false;
        on_delete_dialog([&](DeleteDaysDialog *d)
        {
            listing=d->listing();
            obs_text=d->box(pppdelete::Kind::Observations)->text();
            res_text=d->box(pppdelete::Kind::Results)->text();
            prod_text=d->box(pppdelete::Kind::Products)->text();
            all_on=true;
            //(a picture of it, when asked for)
            if(qEnvironmentVariableIsSet("PPP_DELETE_SHOT"))d->grab().save(qEnvironmentVariable("PPP_DELETE_SHOT")+"_past.png");
            for(pppdelete::Kind k:{pppdelete::Kind::Observations,pppdelete::Kind::Results,pppdelete::Kind::Products})
                all_on=all_on&&d->box(k)->isEnabled()&&d->box(k)->isChecked();
            d->accept();
        },&seen);
        QKeyEvent del(QEvent::KeyPress,Qt::Key_Delete,Qt::NoModifier);
        QApplication::sendEvent(days,&del);
        QApplication::processEvents();
        CHECK(seen);
        std::printf("Delete day, a past day: %s | %s | %s\n%s\n",qPrintable(obs_text),qPrintable(res_text),
                    qPrintable(prod_text),qPrintable(listing));
        CHECK(all_on);
        CHECK(obs_text=="Observations: 2 files, "+pppdelete::size_text(obs_bytes));
        CHECK(res_text=="Results: 2 files, "+pppdelete::size_text(res_bytes));
        CHECK(prod_text=="Products: 1 folder, "+pppdelete::size_text(5100));
        CHECK(pppdelete::size_text(5100)=="5.0 KB");
        CHECK(listing.contains(a_file+" ("+pppdelete::size_text(a_bytes)+")"));
        CHECK(listing.contains(a_file+".part1 (1000 bytes)"));
        CHECK(listing.contains("RESULT_"+yyyyddd(a)+".json ("));
        CHECK(listing.contains("RESULT_"+yyyyddd(a)+"_wum-nrt_"+yyyyddd(a)+"0600.json ("));
        CHECK(listing.contains(pppdelete::products_dir(r.cache,a)+"/ (5.0 KB)"));
        CHECK(!listing.contains("antex"));
        CHECK(!QFileInfo::exists(r.station+"/"+a_file));
        CHECK(!QFileInfo::exists(r.station+"/"+a_file+".part1"));
        CHECK(!QFileInfo::exists(r.results+"/RESULT_"+yyyyddd(a)+".json"));
        CHECK(!QFileInfo::exists(r.results+"/RESULT_"+yyyyddd(a)+"_wum-nrt_"+yyyyddd(a)+"0600.json"));
        CHECK(!QFileInfo::exists(pppdelete::products_dir(r.cache,a)));
        CHECK(QFileInfo::exists(r.cache+"/antex/igs20.atx"));
        CHECK(QFileInfo::exists(pppdelete::products_dir(r.cache,b)));
        const QStringList tr=trashed();
        CHECK(tr.size()==trash_before.size()+5);
        CHECK(tr.contains(a_file)&&tr.contains(a_file+".part1")&&tr.contains("RESULT_"+yyyyddd(a)+".json"));
        CHECK(tr.contains(QString("%1").arg(a.dayOfYear(),3,10,QChar('0'))));
        CHECK(QFileInfo::exists(tmp+"/Trash/info/"+a_file+".trashinfo"));
        CHECK(days->count()==3);
        CHECK(row_of(a)<0);
        CHECK(current_is(b));
        CHECK(map_gone==1);
    }

    //2: results alone, by the action: the file stays, the day not yet
    {
        days->setCurrentRow(row_of(b));
        QApplication::processEvents();
        bool seen=false;
        on_delete_dialog([&](DeleteDaysDialog *d)
        {
            d->box(pppdelete::Kind::Observations)->setChecked(false);
            d->box(pppdelete::Kind::Products)->setChecked(false);
            CHECK(d->listing().contains("kept: "+QDir::toNativeSeparators(r.station+"/"+b_file)));
            CHECK(d->listing().contains("\n      observations unticked"));
            d->accept();
        },&seen);
        tab.delete_action()->trigger();
        QApplication::processEvents();
        CHECK(seen);
        CHECK(QFileInfo::exists(r.station+"/"+b_file));
        CHECK(!QFileInfo::exists(r.results+"/RESULT_"+yyyyddd(b)+".json"));
        CHECK(QFileInfo::exists(pppdelete::products_dir(r.cache,b)));
        CHECK(days->count()==3);
        CHECK(current_is(b));
        const int i=row_of(b);
        CHECK((i>=0)&&days->item(i)->text().contains("not yet"));
        CHECK(map_gone==1);
    }

    //3: today's file protected; its result can go
    {
        days->setCurrentRow(row_of(today));
        QApplication::processEvents();
        bool seen=false,obs_off=false;
        QString tip,listing;
        on_delete_dialog([&](DeleteDaysDialog *d)
        {
            QCheckBox *o=d->box(pppdelete::Kind::Observations);
            obs_off=!o->isEnabled()&&!o->isChecked();
            if(qEnvironmentVariableIsSet("PPP_DELETE_SHOT"))d->grab().save(qEnvironmentVariable("PPP_DELETE_SHOT")+"_today.png");
            tip=o->toolTip();
            listing=d->listing();
            CHECK(d->box(pppdelete::Kind::Results)->isEnabled()&&d->box(pppdelete::Kind::Results)->isChecked());
            CHECK(d->kinds()==QVector<pppdelete::Kind>({pppdelete::Kind::Results,pppdelete::Kind::Products}));
            d->accept();
        },&seen);
        tab.delete_action()->trigger();
        QApplication::processEvents();
        CHECK(seen);
        std::printf("Delete day, today: the observations' tooltip: %s\n",qPrintable(tip));
        CHECK(obs_off);
        CHECK(tip.contains("today's file"));
        CHECK(listing.contains("kept: "+QDir::toNativeSeparators(r.station+"/"+t_file)));
        CHECK(listing.contains("\n      today's file: its GPS day isn't over"));
        CHECK(QFileInfo::exists(r.station+"/"+t_file));
        CHECK(!QFileInfo::exists(r.results+"/RESULT_"+yyyyddd(today)+".json"));
        CHECK(!QFileInfo::exists(pppdelete::products_dir(r.cache,today)));
        CHECK(days->count()==3);
        CHECK(current_is(today));
    }
    //(and a file written to a minute ago, of a past day: kept too)
    {
        const pppdelete::Day p=pppdelete::plan(r.station,b_file,b,r.cache,today,
                                               QFileInfo(r.station+"/"+b_file).lastModified().addSecs(60));
        CHECK(!p.items.isEmpty()&&(p.items[0].kind==pppdelete::Kind::Observations)&&p.items[0].keep.contains("last 10 minutes"));
    }

    //4: two days at once (b's file and c's): both rows go, today's left chosen
    {
        days->clearSelection();
        days->setCurrentRow(row_of(b));
        days->item(row_of(c))->setSelected(true);
        QApplication::processEvents();
        CHECK(days->selectedItems().size()==2);
        bool seen=false;
        QString title,listing;
        on_delete_dialog([&](DeleteDaysDialog *d)
        {
            title=d->windowTitle();
            listing=d->listing();
            d->accept();
        },&seen);
        tab.delete_action()->trigger();
        QApplication::processEvents();
        CHECK(seen);
        CHECK(title=="Delete 2 days' data");
        CHECK(listing.contains(b.toString("ddd d MMM yyyy"))&&listing.contains(c.toString("ddd d MMM yyyy")));
        CHECK(!QFileInfo::exists(r.station+"/"+b_file));
        CHECK(!QFileInfo::exists(r.results+"/RESULT_"+yyyyddd(c)+".json"));
        CHECK(!QFileInfo::exists(pppdelete::products_dir(r.cache,b))&&!QFileInfo::exists(pppdelete::products_dir(r.cache,c)));
        CHECK(days->count()==1);
        CHECK(current_is(today));
        CHECK(QFileInfo::exists(r.cache+"/antex/igs20.atx"));
    }
    //5: Cancel leaves everything
    {
        bool seen=false;
        on_delete_dialog([&](DeleteDaysDialog *d){d->reject();},&seen);
        tab.delete_action()->trigger();
        QApplication::processEvents();
        CHECK(seen);
        CHECK(QFileInfo::exists(r.station+"/"+t_file));
        CHECK(days->count()==1);
    }
}
#endif

#ifdef Q_OS_UNIX
//(a window an action opens and waits on (a dialog's exec(), a message box),
//F run on it from its own event loop, as a user would; SEEN says one came)
template<class W>
static void on_modal(const std::function<void(W*)> &f,bool *seen)
{
    *seen=false;
    QTimer *t=new QTimer;
    QElapsedTimer age;
    age.start();
    QObject::connect(t,&QTimer::timeout,[t,f,seen,age]
    {
        for(QWidget *w:QApplication::topLevelWidgets())
        {
            W *d=qobject_cast<W*>(w);
            if(!d||!d->isVisible())continue;
            t->stop();
            t->deleteLater();
            *seen=true;
            f(d);
            return;
        }
        if(age.elapsed()>5000)
        {
            t->stop();
            t->deleteLater();
        }
    });
    t->start(20);
}

//(BASE's picture with the menus open over it where they are, and OVER, a
//window, in its middle with a shadow, as it opens there: the pictures for
//PPP_DELETE_RESULTS_SHOT)
static QImage with_popups(QWidget *base,QWidget *over=nullptr)
{
    QImage img=base->grab().toImage();
    QPainter p(&img);
    const QPoint origin=base->mapToGlobal(QPoint(0,0));
    for(QWidget *t:QApplication::topLevelWidgets())
        if((t!=base)&&t->isVisible()&&(t->windowType()==Qt::Popup))p.drawPixmap(t->geometry().topLeft()-origin,t->grab());
    if(over)
    {
        const QPixmap d=over->grab();
        const QPoint at((img.width()-d.width())/2,(img.height()-d.height())/2);
        p.fillRect(QRect(at+QPoint(6,6),d.size()),QColor(0,0,0,60));
        p.drawPixmap(at,d);
    }
    return img;
}

//the Result list's deletes (9 Dec 2026), on a past day with four results:
//gnss_ppp's pick (RESULT_YYYYDDD.json: the newest run's 0.2 h) and, kept
//beside it, 8.3 h on the previous day's 06:00 run (the best by the rule),
//1.1 h and 0.1 h. Two chosen (Ctrl) and the Delete key: the window lists
//each with its products, hours, 1 sigma, file and size, and what's left;
//they go to the trash (the scratch XDG_DATA_HOME's), the best stays, and
//so does the map's marker (of the best). Keep only the best: gnss_ppp's
//pick goes and the best takes RESULT_YYYYDDD.json's name, which the Days
//list and the Time series read; the map's marker of the one deleted goes.
//Those on too little data, on another day (a rapid day, a 12 h near-real-
//time result and two short ones). Folded (the heading, like Details; the
//default): no list (9 Dec 2026 evening), the best's line beside the heading,
//"★ Best of 4: ... · click to show all", the Products row not saying it
//again; the Delete key on that line and Delete result... on the best; the
//heading clicked, all of them in the list, the state kept in the settings
//for every day and a new tab; folded again, deleting the best renames the
//next to RESULT_YYYYDDD.json and the heading's line names it. The results
//deleted, one line, the runs in its tooltip. Cancel leaves everything. A day being processed:
//the menu says why first, its actions greyed, and the Delete key says why
//too, deleting nothing
static void test_delete_results()
{
    const Rig r=rig("tab_delete_results");
    {
        //(no look for products (an explicit set), nothing by itself: the
        //lists change only by the test's hand)
        QSettings st;
        st.setValue("ppp/set","wum-nrt");
        st.setValue("ppp/auto_upgrade",false);
        st.remove("ppp_auto/hold_until");
    }
    const QDate today=QDateTime::currentDateTimeUtc().addSecs(18).date();
    const QDate d=today.addDays(-5),e=today.addDays(-6);
    span_file(r.station,d,QTime(0,0),QTime(23,59,30));
    span_file(r.station,e,QTime(0,0),QTime(23,59,30));
    const QString yd=yyyyddd(d),yp=yyyyddd(d.addDays(-1)),ye=yyyyddd(e),yq=yyyyddd(e.addDays(-1));
    auto res=[](const QDate &day,const QString &set,const QString &sp3,qint64 epochs,double sig)
    {
        Fake f=at_point(day,set);
        f.sp3=sp3;
        f.epochs=epochs;
        f.ar="float";
        f.sigma[0]=sig;
        f.sigma[1]=sig*0.8;
        f.sigma[2]=sig*2;
        return f;
    };
    const QString main_d=r.results+"/RESULT_"+yd+".json";
    const QString a2=r.results+"/RESULT_"+yd+"_wum-nrt_"+yd+"0300.json";
    const QString a3=r.results+"/RESULT_"+yd+"_wum-nrt_"+yp+"0600.json";
    const QString a4=r.results+"/RESULT_"+yd+"_wum-nrt_"+yp+"0000.json";
    write_file(main_d,result_json(res(d,"wum-nrt","WUM0MGXNRT_"+yd+"0400_02D_05M_ORB.SP3",24,1.2)));
    write_file(a2,result_json(res(d,"wum-nrt","WUM0MGXNRT_"+yd+"0300_02D_05M_ORB.SP3",132,0.3)));
    write_file(a3,result_json(res(d,"wum-nrt","WUM0MGXNRT_"+yp+"0600_02D_05M_ORB.SP3",1000,0.02)));
    write_file(a4,result_json(res(d,"wum-nrt","WUM0MGXNRT_"+yp+"0000_02D_05M_ORB.SP3",12,2.5)));
    const QString main_e=r.results+"/RESULT_"+ye+".json";
    const QString e2=r.results+"/RESULT_"+ye+"_wum-nrt_"+yq+"0600.json";
    const QString e3=r.results+"/RESULT_"+ye+"_wum-nrt_"+yq+"1200.json";
    const QString e4=r.results+"/RESULT_"+ye+"_wum-nrt_"+yq+"1800.json";
    write_file(main_e,result_json(res(e,"wum-rap","WUM0MGXRAP_"+ye+"0000_01D_05M_ORB.SP3",2880,0.01)));
    write_file(e2,result_json(res(e,"wum-nrt","WUM0MGXNRT_"+yq+"0600_02D_05M_ORB.SP3",24,0.9)));
    write_file(e3,result_json(res(e,"wum-nrt","WUM0MGXNRT_"+yq+"1200_02D_05M_ORB.SP3",36,0.7)));
    write_file(e4,result_json(res(e,"wum-nrt","WUM0MGXNRT_"+yq+"1800_02D_05M_ORB.SP3",1440,0.05)));
    const QStringList trash_before=trashed();
    //(pictures, when asked for: the menu and the windows)
    const QString shots=qEnvironmentVariable("PPP_DELETE_RESULTS_SHOT");
    if(!shots.isEmpty())QDir().mkpath(shots);

    const QString points_file=tmp+"/tab_delete_results_points/points.json";
    QDir().mkpath(QFileInfo(points_file).absolutePath());
    SurveyPoints pts(nullptr,points_file);
    PppTab tab(&pts);
    int map_gone=0;
    QObject::connect(&tab,&PppTab::map_result_deleted,[&map_gone]{map_gone++;});
    tab.resize(1920,1080);
    tab.show();
    QApplication::processEvents();
    QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
    QListWidget *list=tab.findChild<QListWidget*>("ppp_results_list");
    QLabel *note=tab.findChild<QLabel*>("ppp_day_note");
    QPushButton *map=nullptr;
    for(QPushButton *p:tab.findChildren<QPushButton*>())if(p->text()=="Show on map")map=p;
    CHECK(days&&list&&note&&map);
    if(!days||!list||!note||!map)return;
    //(folded, the default: the best alone, so one at a time; unfolded, several: below)
    CHECK(list->selectionMode()==QAbstractItemView::SingleSelection);
    auto row_of=[&](const QDate &x)
    {
        for(int i=0;i<days->count();i++)if(days->item(i)->text().contains(x.toString("ddd d MMM yyyy")))return i;
        return -1;
    };
    days->setCurrentRow(row_of(d));
    QApplication::processEvents();
    CHECK(list->count()==4);
    for(int i=0;i<list->count();i++)std::printf("  result %d: %s\n",i,qPrintable(list->item(i)->text().replace('\n'," | ")));
    if(list->count()!=4)return;
    CHECK(list->item(0)->text().startsWith("★ Best: ")&&list->item(0)->text().contains("06:00 UTC run"));
    CHECK(list->item(1)->text().contains("03:00 UTC run"));
    CHECK(list->item(2)->text().contains("04:00 UTC run"));
    CHECK(list->item(3)->text().contains("0.1 h used"));
    //(the best on the map)
    CHECK(list->currentRow()==0);
    map->click();
    QToolButton *head=tab.findChild<QToolButton*>("ppp_results_title");
    QLabel *count=tab.findChild<QLabel*>("ppp_results_count");
    CHECK(head&&count);
    if(!head||!count)return;

    //0: folded, the default: the best alone, the count beside the heading;
    //the Delete key on the best (cancelled). The heading clicked: all of
    //them, kept for a new tab
    {
        CHECK(head->text()=="Results for "+pppjob::day_name(d));
        CHECK(!head->isChecked()&&(head->arrowType()==Qt::RightArrow));
        CHECK(!QSettings().value("ppp_tab/results_open",false).toBool());
        CHECK(!list->isRowHidden(0)&&list->isRowHidden(1)&&list->isRowHidden(2)&&list->isRowHidden(3));
        //(no list folded (9 Dec 2026 evening): the panel is the best, and the
        //heading's line says which, its list row whole in the tooltip; the
        //Products row doesn't say it again)
        std::printf("  folded: %s\n",qPrintable(count->text()));
        CHECK(!list->isVisible());
        CHECK(count->isVisible()&&count->text().startsWith("★ Best of 4: Wuhan preliminary, the ")&&
              count->text().contains("06:00 UTC run (observed until "+d.toString("d MMM")+" 06:00 UTC)")&&
              !count->text().contains("click")&&!count->text().contains("<a "));
        CHECK(count->toolTip().startsWith(list->item(0)->text())&&count->toolTip().contains("Used: WUM0MGXNRT_"+yp+"0600"));
        QLabel *products=tab.findChild<QLabel*>("ppp_products");
        CHECK(products&&!products->isVisible()&&products->text().contains("06:00 UTC run"));
        CHECK(list->selectionMode()==QAbstractItemView::SingleSelection);
        CHECK((tab.delete_results_action()->text()=="Delete result…")&&tab.delete_results_action()->isEnabled());
        if(!shots.isEmpty())tab.grab().save(shots+"/results_folded.png");
        bool seen=false;
        QString title,listing;
        on_modal<DeleteResultsDialog>([&](DeleteResultsDialog *dlg)
        {
            title=dlg->windowTitle();
            listing=dlg->listing();
            dlg->reject();
        },&seen);
        //(the Delete key on the best's line, as the list's row)
        QKeyEvent del(QEvent::KeyPress,Qt::Key_Delete,Qt::NoModifier);
        QApplication::sendEvent(count,&del);
        QApplication::processEvents();
        CHECK(seen);
        CHECK(title=="Delete a result");
        CHECK(listing.startsWith("★ Best: ")&&listing.contains(QFileInfo(a3).fileName()));
        CHECK(QFileInfo::exists(a3)&&(list->count()==4));
        head->click();
        QApplication::processEvents();
        CHECK(head->isChecked()&&(head->arrowType()==Qt::DownArrow));
        CHECK(list->isVisible());
        CHECK(!list->isRowHidden(1)&&!list->isRowHidden(2)&&!list->isRowHidden(3));
        CHECK(list->selectionMode()==QAbstractItemView::ExtendedSelection);
        std::printf("  unfolded: %s\n",qPrintable(count->text()));
        CHECK(count->text()=="(all 4 results)");
        CHECK(products&&products->isVisible());
        CHECK(QSettings().value("ppp_tab/results_open").toBool());
        if(!shots.isEmpty())tab.grab().save(shots+"/results_unfolded.png");
        //(the times, UTC (the user, 9 Dec 2026): the day with its GPS day,
        //the run with what it covers, the data's span, the epoch said as
        //what it is; every time followed by UTC, the local zone only in the
        //brackets after one, with local time chosen and without; the Days
        //list and the Time series too)
        {
            CHECK(list->item(0)->text().contains("06:00 UTC run (observed until "+d.toString("d MMM")+" 06:00 UTC)"));
            CHECK(list->item(0)->toolTip().contains("named by when it starts: this one ")&&list->item(0)->toolTip().contains("Product times are GPS time, 18 s ahead of UTC"));
            QLabel *ih=tab.findChild<QLabel*>("ppp_itrf_head");
            CHECK(ih&&timescan::plain(ih->text()).startsWith("ITRF2020 at\n")&&timescan::plain(ih->text()).endsWith(" UTC")&&
                  ih->toolTip().startsWith("The time this position is at: the middle of the data"));
            CHECK(days->item(row_of(d))->text().startsWith("✓ "+pppjob::day_name(d)));
            const QStringList zones{"NZDT","NZST","UTC+13","UTC+12"};
            TimeShown::set_local_zone(QTimeZone("Pacific/Auckland"));
            for(bool local:{false,true})
            {
                TimeShown::set_local_too(local);
                QApplication::processEvents();
                days->setCurrentRow(row_of(e));
                QApplication::processEvents();
                days->setCurrentRow(row_of(d));
                QApplication::processEvents();
                int n_days=0,n_series=0;
                QStringList bad=timescan::check(&tab,zones,&n_days);
                tab.show_page("Time series");
                QApplication::processEvents();
                bad<<timescan::check(&tab,zones,&n_series);
                for(const QString &b:bad)std::fprintf(stderr,"  time rule (local time %s): %s\n",local?"on":"off",qPrintable(b));
                CHECK(bad.isEmpty()&&(n_days>100));
                std::printf("  the time rule on the PPP tab (local time %s): %d texts read, %d breaks\n",local?"on":"off",
                            n_days+n_series,(int)bad.size());
                if(!shots.isEmpty())
                {
                    tab.grab().save(shots+(local?"/series_local.png":"/series.png"));
                    tab.show_page("Days");
                    QApplication::processEvents();
                    if(local)tab.grab().save(shots+"/results_unfolded_local.png");
                    else days->grab().save(shots+"/days_list.png");
                }
                tab.show_page("Days");
                QApplication::processEvents();
            }
            TimeShown::set_local_too(false);
            TimeShown::set_local_zone(QTimeZone());
            QApplication::processEvents();
        }
        //(a new tab, as after a restart: unfolded)
        {
            PppTab again(&pts);
            QToolButton *h2=again.findChild<QToolButton*>("ppp_results_title");
            CHECK(h2&&h2->isChecked()&&(h2->arrowType()==Qt::DownArrow));
        }
    }

    //1: two chosen, the Delete key
    {
        list->clearSelection();
        list->item(1)->setSelected(true);
        list->item(3)->setSelected(true);
        QApplication::processEvents();
        CHECK(list->selectedItems().size()==2);
        CHECK(tab.delete_results_action()->text()=="Delete 2 results…");
        CHECK(tab.delete_results_action()->isEnabled()&&tab.keep_best_action()->isEnabled()&&
              tab.delete_short_action()->isEnabled());
        //(the right click's menu: the three, none greyed)
        const QPoint at=list->viewport()->mapToGlobal(list->visualItemRect(list->item(3)).center());
        QMenu *m=tab.show_results_menu(at);
        //(where the click was: the offscreen screen is smaller than the window)
        m->move(at);
        QApplication::processEvents();
        QStringList texts;
        for(QAction *a:m->actions())if(!a->isSeparator())texts<<a->text()+(a->isEnabled()?QString():QString(" (greyed)"));
        std::printf("  the menu: %s\n",qPrintable(texts.join(" | ")));
        CHECK(texts==QStringList({"Delete 2 results…","Keep only the best…","Delete those with too little data (under 0.5 h)…"}));
        if(!shots.isEmpty())
        {
            pause_for(0.3);
            with_popups(&tab).save(shots+"/results_menu.png");
        }
        m->close();
        QApplication::processEvents();
        const qint64 b2=QFileInfo(a2).size(),b4=QFileInfo(a4).size();
        bool seen=false;
        QString title,listing,after,total;
        on_modal<DeleteResultsDialog>([&](DeleteResultsDialog *dlg)
        {
            title=dlg->windowTitle();
            listing=dlg->listing();
            after=dlg->after();
            QLabel *t=dlg->findChild<QLabel*>("ppp_delete_results_total");
            total=t?t->text():QString();
            if(!shots.isEmpty())
            {
                dlg->grab().save(shots+"/confirm_delete_chosen.png");
                with_popups(&tab,dlg).save(shots+"/confirm_delete_chosen_window.png");
            }
            dlg->accept();
        },&seen);
        QKeyEvent del(QEvent::KeyPress,Qt::Key_Delete,Qt::NoModifier);
        QApplication::sendEvent(list,&del);
        QApplication::processEvents();
        CHECK(seen);
        std::printf("Delete 2 results: %s\n%s\n%s\n",qPrintable(title),qPrintable(listing),qPrintable(after));
        CHECK(title=="Delete 2 results");
        CHECK(total=="To the trash: 2 files, "+pppdelete::size_text(b2+b4)+", from "+r.results);
        CHECK(listing.contains(QFileInfo(a2).fileName()+" ("+pppdelete::size_text(b2)+")"));
        CHECK(listing.contains(QFileInfo(a4).fileName()+" ("+pppdelete::size_text(b4)+")"));
        CHECK(listing.contains("03:00 UTC run")&&listing.contains("1.1 h used")&&listing.contains("0.1 h used"));
        CHECK(listing.contains("float, σ E 300 mm"));
        CHECK(listing.contains("too little data for PPP to settle"));
        CHECK(!listing.contains("★"));
        CHECK(after.startsWith("Left: 2 results. The day's best (★) stays: ")&&after.contains("06:00 UTC run"));
        CHECK(!QFileInfo::exists(a2)&&!QFileInfo::exists(a4));
        CHECK(QFileInfo::exists(a3)&&QFileInfo::exists(main_d));
        const QStringList tr=trashed();
        CHECK(tr.size()==trash_before.size()+2);
        CHECK(tr.contains(QFileInfo(a2).fileName())&&tr.contains(QFileInfo(a4).fileName()));
        CHECK(list->count()==2);
        if(list->count()==2)
        {
            CHECK(list->item(0)->text().startsWith("★ Best: ")&&list->item(0)->text().contains("06:00 UTC run"));
            CHECK(list->item(1)->text().contains("04:00 UTC run"));
        }
        CHECK((row_of(d)>=0)&&(days->currentRow()==row_of(d)));
        CHECK(map_gone==0);
        CHECK(pppdelete::deleted_runs(d).size()==2);
        //(one line, the runs and the rule in its tooltip: until 9 Dec 2026
        //evening a paragraph above the results)
        QLabel *gone=tab.findChild<QLabel*>("ppp_deleted_note");
        CHECK(gone);
        if(gone)
        {
            std::printf("  deleted: %s | %s\n",qPrintable(gone->text()),qPrintable(gone->toolTip()));
            CHECK(gone->isVisible()&&(gone->text()=="2 results deleted here; automatic runs won't remake them"));
            CHECK(gone->toolTip().startsWith("Deleted here: ")&&gone->toolTip().contains("03:00 UTC run")&&
                  gone->toolTip().contains("won't make a deleted result again"));
        }
        CHECK(!note->text().contains("Deleted here"));
    }

    //2: Keep only the best: gnss_ppp's pick goes, the best takes its name;
    //the map's marker was of the one deleted
    {
        list->setCurrentRow(1);
        QApplication::processEvents();
        map->click();
        CHECK(tab.keep_best_action()->isEnabled());
        bool seen=false;
        QString title,listing,after;
        QString question;
        on_modal<DeleteResultsDialog>([&](DeleteResultsDialog *dlg)
        {
            title=dlg->windowTitle();
            listing=dlg->listing();
            after=dlg->after();
            QLabel *h=dlg->findChild<QLabel*>("ppp_delete_results_head");
            question=h?h->text():QString();
            if(!shots.isEmpty())
            {
                dlg->grab().save(shots+"/confirm_keep_best.png");
                with_popups(&tab,dlg).save(shots+"/confirm_keep_best_window.png");
            }
            dlg->accept();
        },&seen);
        tab.keep_best_action()->trigger();
        QApplication::processEvents();
        CHECK(seen);
        std::printf("Keep only the best: %s\n%s\n%s\n",qPrintable(title),qPrintable(listing),qPrintable(after));
        CHECK(title=="Keep only the best result");
        CHECK(question=="Keep only the best (★): move 1 of the 2 results for "+pppjob::day_name(d)+" to the trash?");
        CHECK(listing.contains("RESULT_"+yd+".json (")&&listing.contains("04:00 UTC run"));
        CHECK(after.startsWith("Left: 1 result. The day's best (★) stays: ")&&after.contains("It takes the name RESULT_"+yd+".json"));
        CHECK(!QFileInfo::exists(a3));
        const pppjob::DayStatus st=pppjob::day_status(r.results,d);
        CHECK((st.state==pppjob::DayState::Processed)&&st.result.sp3.contains(yp+"0600"));
        CHECK(trashed().contains("RESULT_"+yd+".json"));
        CHECK(list->count()==1);
        if(list->count()==1)CHECK(list->item(0)->text().startsWith("★ Best: ")&&list->item(0)->text().contains("06:00 UTC run"));
        CHECK(map_gone==1);
        //(the Days list and the Time series read the best now)
        const int i=row_of(d);
        CHECK((i>=0)&&days->item(i)->text().startsWith("✓ ")&&days->item(i)->text().contains("8.3 h used"));
        bool in_series=false;
        for(const auto &row:tab.series_view()->series().rows)if(row.in.day==d)in_series=row.in.result.sp3.contains(yp+"0600");
        CHECK(in_series);
        CHECK(pppdelete::deleted_runs(d).size()==3);
        //(one left: nothing but it to keep)
        CHECK(!tab.keep_best_action()->isEnabled());
    }

    //3: too little data, on the other day; folded, the best deleted, the next
    //renamed to the day's RESULT and shown; then Cancel leaves everything
    {
        days->setCurrentRow(row_of(e));
        QApplication::processEvents();
        CHECK(list->count()==4);
        CHECK(!list->isRowHidden(3));
        CHECK(tab.delete_short_action()->isEnabled());
        bool seen=false;
        QString title,listing,after;
        on_modal<DeleteResultsDialog>([&](DeleteResultsDialog *dlg)
        {
            title=dlg->windowTitle();
            listing=dlg->listing();
            after=dlg->after();
            if(!shots.isEmpty())dlg->grab().save(shots+"/confirm_too_little.png");
            dlg->accept();
        },&seen);
        tab.delete_short_action()->trigger();
        QApplication::processEvents();
        CHECK(seen);
        std::printf("Too little data: %s\n%s\n%s\n",qPrintable(title),qPrintable(listing),qPrintable(after));
        CHECK(title=="Delete the results on too little data (under 0.5 h)");
        CHECK(listing.contains(QFileInfo(e2).fileName())&&listing.contains(QFileInfo(e3).fileName()));
        CHECK(!listing.contains(QFileInfo(e4).fileName()));
        CHECK(after.startsWith("Left: 2 results. The day's best (★) stays: Wuhan rapid")&&!after.contains("takes the name"));
        CHECK(!QFileInfo::exists(e2)&&!QFileInfo::exists(e3)&&QFileInfo::exists(main_e)&&QFileInfo::exists(e4));
        CHECK(list->count()==2);
        CHECK(!tab.delete_short_action()->isEnabled());
        //(folded: the Delete key on the best, the rapid one, RESULT_YYYYDDD.json;
        //the 12 h run's takes its name, and the folded list shows it)
        head->click();
        QApplication::processEvents();
        CHECK(!head->isChecked()&&list->isRowHidden(1)&&!QSettings().value("ppp_tab/results_open").toBool());
        CHECK(!list->isVisible()&&count->text().startsWith("★ Best of 2: Wuhan rapid"));
        on_modal<DeleteResultsDialog>([&](DeleteResultsDialog *dlg)
        {
            title=dlg->windowTitle();
            listing=dlg->listing();
            after=dlg->after();
            dlg->accept();
        },&seen);
        {
            QKeyEvent del(QEvent::KeyPress,Qt::Key_Delete,Qt::NoModifier);
            QApplication::sendEvent(count,&del);
        }
        QApplication::processEvents();
        CHECK(seen);
        std::printf("Folded, the best: %s\n%s\n%s\n",qPrintable(title),qPrintable(listing),qPrintable(after));
        CHECK(title=="Delete a result");
        CHECK(listing.startsWith("★ Best: Wuhan rapid")&&listing.contains("RESULT_"+ye+".json ("));
        CHECK(after.startsWith("Left: 1 result. The day's best (★) then: ")&&after.contains("18:00 UTC run")&&
              after.contains("It takes the name RESULT_"+ye+".json"));
        CHECK(!QFileInfo::exists(e4)&&pppjob::day_status(r.results,e).result.sp3.contains(yq+"1800"));
        CHECK(list->count()==1);
        if(list->count()==1)
            CHECK(!list->isRowHidden(0)&&list->item(0)->text().startsWith("★ Best: ")&&list->item(0)->text().contains("18:00 UTC run"));
        //(the one left named beside the heading, no click for more)
        CHECK(count->isVisible()&&count->text().startsWith("★ Best: Wuhan preliminary, ")&&
              count->text().contains("18:00 UTC run")&&!count->text().contains("click to show all"));
        if(!shots.isEmpty())tab.grab().save(shots+"/results_folded_after_delete.png");
        on_modal<DeleteResultsDialog>([&](DeleteResultsDialog *dlg){dlg->reject();},&seen);
        QKeyEvent del(QEvent::KeyPress,Qt::Key_Delete,Qt::NoModifier);
        QApplication::sendEvent(count,&del);
        QApplication::processEvents();
        CHECK(seen);
        CHECK(QFileInfo::exists(main_e)&&(list->count()==1));
    }

    //4: the day being processed: why, and nothing deleted
    {
        days->setCurrentRow(row_of(d));
        QApplication::processEvents();
        qputenv("FAKE_PPP_SLOW",yd.toLocal8Bit());
        QPushButton *process=nullptr,*stop=nullptr;
        for(QPushButton *b:tab.findChildren<QPushButton*>())
        {
            if(b->text().startsWith("Process "))process=b;
            if(b->text()=="Stop")stop=b;
        }
        CHECK(process&&stop);
        if(process&&stop)
        {
            process->click();
            CHECK(wait_for([&]{return stop->isEnabled();},5));
            QMenu *m=tab.show_results_menu();
            QApplication::processEvents();
            const QList<QAction*> acts=m->actions();
            CHECK(!acts.isEmpty()&&acts[0]->text().startsWith("Can't delete now")&&!acts[0]->isEnabled());
            CHECK(!acts.isEmpty()&&acts[0]->toolTip().contains("can't be deleted until it ends"));
            CHECK(!tab.delete_results_action()->isEnabled()&&!tab.keep_best_action()->isEnabled()&&
                  !tab.delete_short_action()->isEnabled());
            if(!shots.isEmpty())
            {
                pause_for(0.3);
                m->grab().save(shots+"/results_menu_processing.png");
            }
            m->close();
            bool seen=false;
            QString text;
            on_modal<QMessageBox>([&](QMessageBox *b){text=b->text();b->accept();},&seen);
            QKeyEvent del(QEvent::KeyPress,Qt::Key_Delete,Qt::NoModifier);
            QApplication::sendEvent(count,&del);
            QApplication::processEvents();
            CHECK(seen);
            std::printf("  the day being processed: %s\n",qPrintable(text));
            CHECK(text.contains("is processing "+pppjob::day_name(d)+" now")&&text.contains("can't be deleted"));
            CHECK(QFileInfo::exists(main_d));
            stop->click();
            //(the run seen to end (the process is looked at once a second):
            //Process is back. Stop greys at once, on the click)
            CHECK(wait_for([&]{return process->isEnabled();},10));
            pause_for(0.5);
            QSettings().remove("ppp_auto/hold_until");
            CHECK(QFileInfo::exists(main_d));
            //(followed within the tab's second)
            CHECK(wait_for([&]{return tab.delete_results_action()->isEnabled();},5));
        }
        qputenv("FAKE_PPP_SLOW","none");
    }
    std::printf("the Result list's deletes: two chosen to the trash, keep only the best (the best renamed to the day's "
                "RESULT), too little data, Cancel, and the day being processed protected\n");
}

//the Time series page and the Days page linked, and a day processed again
//from the series' right click (the user, 29 Dec 2026: "there is no link
//between clicking on one entry and the days tab, they should be linked ...
//right click on a day in the time series and try to process again say for
//when i want to do the final"). PPP_LINK_SHOT=DIR: pictures
static void test_series_links()
{
    const QString prog=pppjob::find_program();
    if(!prog.endsWith("/fake_bin/gnss_ppp")){CHECK(false);return;}
    const QString shots=qEnvironmentVariable("PPP_LINK_SHOT");
    if(!shots.isEmpty())QDir().mkpath(shots);
    const Rig r=rig("tab_series_links");
    {
        QSettings st;
        st.setValue("ppp/auto_upgrade",false);
        st.remove("ppp_auto/hold_until");
        //(no hourly look in the test's few seconds)
        st.setValue("ppp_check/last",QDateTime::currentDateTimeUtc());
    }
    const QDate today=QDateTime::currentDateTimeUtc().addSecs(18).date();
    const QDate a=today.addDays(-20),b=today.addDays(-19),c=today.addDays(-18),raw=today.addDays(-17);
    for(const QDate &d:{a,b,c,raw})span_file(r.station,d,QTime(0,0),QTime(23,59,30));
    write_file(r.results+"/RESULT_"+yyyyddd(a)+".json",result_json(at_point(a,"wum-fin")));
    write_file(r.results+"/RESULT_"+yyyyddd(b)+".json",result_json(at_point(b,"gfz-rap")));
    write_file(r.results+"/RESULT_"+yyyyddd(c)+".json",result_json(at_point(c,"gfz-rap")));
    //(what a run of b and of c writes: CODE's final)
    write_file(r.fake+"/result_"+yyyyddd(b)+".json",result_json(at_point(b,"cod-fin")));
    write_file(r.fake+"/result_"+yyyyddd(c)+".json",result_json(at_point(c,"cod-fin")));
    const QString points_file=tmp+"/tab_links_points/points.json";
    QDir().mkpath(QFileInfo(points_file).absolutePath());
    SurveyPoints pts(nullptr,points_file);
    PppTab tab(&pts);
    tab.resize(1500,900);
    tab.show();
    QApplication::processEvents();
    QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
    QPushButton *process=tab.findChild<QPushButton*>("ppp_process");
    PppSeriesView *series=tab.series_view();
    QTableWidget *table=series?series->table_widget():nullptr;
    QLabel *line=tab.run_state_label();
    CHECK(days&&process&&table&&line);
    if(!days||!process||!table||!line)return;
    auto chosen=[&](const QDate &d){return days->currentItem()&&days->currentItem()->text().contains(pppjob::day_name(d));};
    auto row_of=[&](const QDate &d)
    {
        for(int i=0;i<table->rowCount();i++)if(table->item(i,0)->text().contains(pppjob::day_name(d)))return i;
        return -1;
    };
    auto list_row_of=[&](const QDate &d)
    {
        for(int i=0;i<days->count();i++)if(days->item(i)->text().contains(pppjob::day_name(d)))return i;
        return -1;
    };
    CHECK((table->rowCount()==3)&&(days->count()==4));
    //1: a row chosen here is the day chosen there, the page kept, as often
    //as another's chosen
    for(const QDate &d:{a,c,b,a})
    {
        table->setCurrentCell(row_of(d),2);
        QApplication::processEvents();
        CHECK(chosen(d)&&(days->selectedItems().size()==1));
        CHECK(table->currentRow()==row_of(d));
        CHECK(process->text().contains(pppjob::day_short(d,false,true)));
    }
    //2: and a day chosen there is the row chosen here; one with no result
    //yet has none
    for(const QDate &d:{b,c})
    {
        days->setCurrentRow(list_row_of(d));
        QApplication::processEvents();
        CHECK(table->currentRow()==row_of(d));
        CHECK(table->selectionModel()->isRowSelected(row_of(d),QModelIndex()));
        CHECK(chosen(d));
    }
    days->setCurrentRow(list_row_of(raw));
    QApplication::processEvents();
    CHECK((table->currentRow()==-1)&&table->selectedItems().isEmpty()&&chosen(raw));
    //(the list read again: the choice kept in both)
    table->setCurrentCell(row_of(c),0);
    QApplication::processEvents();
    if(QToolButton *again=tab.findChild<QToolButton*>("ppp_refresh"))again->click();
    QApplication::processEvents();
    CHECK(chosen(c)&&(table->currentRow()==row_of(c)));
    //(choosing days, in either, starts nothing: no run, no look for products
    //(the user, 29 Dec: an automatic run took for the click's))
    pause_for(1.5);
    {
        const QString calls=read_all(r.fake+"/calls.log");
        CHECK((count_of(calls,"run ")==0)&&(count_of(calls,"check ")==0));
        CHECK(!line->isVisible());
    }
    //3: the menu's Process again: its words by the product set, then b's run
    //while c is the day chosen: b chosen in both, the page kept, the run
    //said here, the menu's waiting while it goes, and the row final after
    auto process_action=[&](QMenu *m)->QAction*
    {
        if(m)for(QAction *x:m->actions())if(x->objectName()=="ppp_series_process")return x;
        return nullptr;
    };
    CHECK(series->day_menu(-1)==nullptr);
    CHECK(!line->isVisible());
    qputenv("FAKE_PPP_PAUSE","2");
    {
        std::unique_ptr<QMenu> m(series->day_menu(row_of(b)));
        QAction *x=process_action(m.get());
        CHECK(x&&x->isEnabled()&&(x->text()=="Process "+pppjob::day_short(b,false)+" again with the best products out now"));
        if(!shots.isEmpty())
        {
            m->popup(tab.mapToGlobal(QPoint(300,260)));
            QApplication::processEvents();
            m->grab().save(shots+"/menu.png");
            m->hide();
        }
        if(x)x->trigger();
    }
    CHECK(wait_for([&]{return line->isVisible()&&!process->isEnabled();},5));
    CHECK(tab.run_panel()->title()=="Run: "+pppjob::day_name(b));
    CHECK(chosen(b)&&(table->currentRow()==row_of(b)));
    {
        std::unique_ptr<QMenu> m(series->day_menu(row_of(c)));
        QAction *x=process_action(m.get());
        CHECK(x&&!x->isEnabled()&&x->text().contains("a run is going"));
    }
    if(!shots.isEmpty())tab.grab().save(shots+"/running.png");
    //(another day looked at meanwhile: the run goes on, its box stays)
    table->setCurrentCell(row_of(a),0);
    QApplication::processEvents();
    CHECK(chosen(a)&&line->isVisible()&&(tab.run_panel()->title()=="Run: "+pppjob::day_name(b)));
    CHECK(wait_for([&]{return process->isEnabled();},15));
    const QStringList runs=calls_of(read_all(r.fake+"/calls.log"),"run");
    CHECK((runs.size()==1)&&runs[0].contains("_R_"+yyyyddd(b))&&!runs[0].contains("--force"));
    CHECK(chosen(a)&&(table->currentRow()==row_of(a)));
    //(the kind of products in the list; the centre in its tooltip)
    std::printf("  b's and c's products: \"%s\" (%s), \"%s\" (%s)\n",qPrintable(table->item(row_of(b),1)->text()),
                qPrintable(table->item(row_of(b),1)->toolTip().section('\n',0,0)),qPrintable(table->item(row_of(c),1)->text()),
                qPrintable(table->item(row_of(c),1)->toolTip().section('\n',0,0)));
    CHECK((table->item(row_of(b),1)->text()=="Final")&&table->item(row_of(b),1)->toolTip().startsWith("CODE final"));
    CHECK((table->item(row_of(c),1)->text()=="Rapid")&&table->item(row_of(c),1)->toolTip().startsWith("GFZ rapid"));
    std::printf("  the run line after b's run: %s\n",qPrintable(timescan::plain(line->text())));
    if(!shots.isEmpty())tab.grab().save(shots+"/finished.png");
    //4: nothing better out: kept, said so, and Process again anyway forces it
    qunsetenv("FAKE_PPP_PAUSE");
    qputenv("FAKE_PPP_UNCHANGED",yyyyddd(c).toLocal8Bit());
    qputenv("FAKE_PPP_WHEN","2026-12-08T21:04:33Z");
    {
        std::unique_ptr<QMenu> m(series->day_menu(row_of(c)));
        if(QAction *x=process_action(m.get()))x->trigger();
    }
    CHECK(wait_for([&]{return process->isEnabled()&&line->text().contains("Nothing has changed");},15));
    std::printf("  a day with nothing better out: %s\n",qPrintable(timescan::plain(line->text())));
    CHECK(line->isVisible()&&line->text().contains("for "+pppjob::day_short(c))&&
          line->text().contains("<a href=\"again\">Process again anyway</a>"));
    emit line->linkActivated("again");
    CHECK(wait_for([&]{return process->isEnabled()&&line->text().startsWith("Finished at ");},15));
    const QStringList runs2=calls_of(read_all(r.fake+"/calls.log"),"run");
    CHECK((runs2.size()==3)&&!runs2[1].contains("--force")&&runs2[2].contains("--force")&&runs2[2].contains("_R_"+yyyyddd(c)));
    CHECK(chosen(c));
    for(const char *v:{"FAKE_PPP_UNCHANGED","FAKE_PPP_WHEN","FAKE_PPP_PAUSE"})qunsetenv(v);
    std::printf("the time series and the Days list choose the same day, both ways; Process again from the series' menu\n");
}

//no automatic re-creation (9 Dec 2026): a past day's only result deleted
//(the 06:00 near-real-time run's), with Process each day by itself and
//Process again automatically on. With the day's look for products finding
//that run still the newest, the day (no result now) isn't run by itself:
//it's asked about, the log says why it's left, and so does the Result
//panel. After a restart with a newer run out (the deleted run kept in the
//settings), it is, once, and the newer run's result is written
//(Process when nothing has changed (the user, 9 Dec 2026: it "still reads
//the entire day and calculates the solution again"): gnss_ppp keeps the
//day's result and says so (the stand-in as gnss_ppp: "@step kind=inputs
//... unchanged=1"). The Run panel's state line says it plainly with
//"Process again anyway", the console too, the steps after the products
//"not needed", the result as it was; the times on the tab by the UTC rule.
//"Process again anyway" runs gnss_ppp --force, which computes, and says why
//while it runs. And the automatic re-processing gets the same: no --force,
//kept, at most auto_tries runs. PPP_SKIP_SHOT=DIR: pictures)
static void test_skip_unchanged()
{
    const QString prog=pppjob::find_program();
    CHECK(prog.endsWith("/fake_bin/gnss_ppp"));
    if(!prog.endsWith("/fake_bin/gnss_ppp"))return;
    const QString shots=qEnvironmentVariable("PPP_SKIP_SHOT");
    if(!shots.isEmpty())QDir().mkpath(shots);
    const QStringList zones{"NZDT","NZST","UTC+13","UTC+12"};
    const QDate today=QDateTime::currentDateTimeUtc().addSecs(18).date();
    {
        const Rig r=rig("tab_skip_unchanged");
        {
            QSettings st;
            st.setValue("ppp/set","wum-fin");
            st.setValue("ppp/auto_upgrade",false);
            st.remove("ppp_auto/hold_until");
        }
        const QDate d=today.addDays(-3);
        span_file(r.station,d,QTime(0,0),QTime(23,59,30));
        const QString yd=yyyyddd(d);
        const QString main_d=r.results+"/RESULT_"+yd+".json";
        write_file(main_d,result_json(at_point(d,"wum-fin")));
        const QString before=read_all(main_d);
        Fake again=at_point(d,"wum-fin");
        again.sigma[0]=0.0031;
        write_file(r.fake+"/result_"+yd+".json",result_json(again));
        qputenv("FAKE_PPP_UNCHANGED",yd.toLocal8Bit());
        qputenv("FAKE_PPP_WHEN","2026-12-08T21:04:33Z");
        const QString points_file=tmp+"/tab_skip_points/points.json";
        QDir().mkpath(QFileInfo(points_file).absolutePath());
        SurveyPoints pts(nullptr,points_file);
        PppTab tab(&pts);
        tab.resize(1920,1080);
        tab.show();
        QApplication::processEvents();
        QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
        QPushButton *process=tab.findChild<QPushButton*>("ppp_process");
        QLabel *state=tab.run_state_label();
        if(!days||!process||!state||!tab.console())
            std::fprintf(stderr,"  skip test: days %p process %p state %p console %p\n",(void*)days,(void*)process,(void*)state,
                         (void*)tab.console());
        CHECK(days&&process&&state&&tab.console());
        if(!days||!process||!state||!tab.console())return;
        for(int i=0;i<days->count();i++)if(days->item(i)->text().contains(d.toString("ddd d MMM yyyy")))days->setCurrentRow(i);
        QApplication::processEvents();
        CHECK(process->isEnabled());
        process->click();
        //(the run ends: kept)
        const bool ended=wait_for([&]{return (count_of(read_all(r.fake+"/calls.log"),"run ")==1)&&process->isEnabled()&&
                                             state->text().contains("Nothing has changed");},15);
        CHECK(ended);
        const QStringList runs=calls_of(read_all(r.fake+"/calls.log"),"run");
        CHECK((runs.size()==1)&&!runs[0].contains("--force"));
        CHECK(read_all(main_d)==before);
        const QString said=state->text();
        std::printf("  kept: the run state: %s\n",qPrintable(timescan::plain(said)));
        CHECK(said.contains("Nothing has changed for "+pppjob::day_short(d)+" since its result of 8 Dec 2026 21:04 UTC: kept, "
                            "not computed again."));
        CHECK(said.contains("<a href=\"again\">Process again anyway</a>"));
        CHECK(state->toolTip().contains("The same data, products and settings"));
        //(the log's line waited for: it can come a moment after the Run
        //column's text; on 11 Dec, on a loaded mini PC, a check made at once
        //failed)
        const QString kept_line=pppjob::day_short(d)+": nothing has changed since its result of 8 Dec 2026 21:04 UTC (the same "
                                "observations, products and options), so that result is kept and the day wasn't read or solved "
                                "again. Process again anyway computes it all the same";
        CHECK(wait_for([&]{return tab.console()->toPlainText().contains(kept_line);},10));
        const QString log=tab.console()->toPlainText();
        CHECK(!log.contains("in the default datum (Settings, Map)"));
        int not_needed=0,kept_row=0;
        for(QLabel *l:tab.findChildren<QLabel*>())
        {
            if(l->text()=="not needed: nothing has changed")not_needed++;
            if(l->text()=="kept: RESULT_"+yd+".json, not computed again")kept_row++;
        }
        CHECK((not_needed==4)&&(kept_row==1));
        //(the day's result shown as before)
        CHECK(pppjob::day_status(r.results,d).state==pppjob::DayState::Processed);
        //(the times on the tab by the rule, with local time and without)
        TimeShown::set_local_zone(QTimeZone("Pacific/Auckland"));
        for(bool local:{false,true})
        {
            TimeShown::set_local_too(local);
            //(the run state is said again at the tab's next tick)
            pause_for(1.3);
            int n=0;
            const QStringList bad=timescan::check(&tab,zones,&n);
            for(const QString &b:bad)std::fprintf(stderr,"  time rule (local time %s): %s\n",local?"on":"off",qPrintable(b));
            CHECK(bad.isEmpty()&&(n>50));
            if(local)CHECK(state->text().contains("8 Dec 2026 21:04 UTC (9 Dec 10:04 NZDT)"));
            if(!shots.isEmpty())tab.grab().save(shots+(local?"/nothing_changed_local.png":"/nothing_changed.png"));
        }
        TimeShown::set_local_too(false);
        TimeShown::set_local_zone(QTimeZone());
        QApplication::processEvents();
        //("Process again anyway": --force, computed, why said while it runs)
        qputenv("FAKE_PPP_WHY","computed%20again%20(--force),%20though%20nothing%20has%20changed");
        qputenv("FAKE_PPP_PAUSE","3");
        emit state->linkActivated("again");
        const bool computing=wait_for([&]{return state->text().contains("Computing: computed again (--force), though nothing "
                                                                        "has changed.");},8);
        CHECK(computing);
        std::printf("  forced, while it runs: %s\n",qPrintable(state->text()));
        if(!shots.isEmpty())tab.grab().save(shots+"/process_again_running.png");
        const bool forced=wait_for([&]{return (count_of(read_all(r.fake+"/calls.log"),"run ")==2)&&process->isEnabled()&&
                                              (read_all(main_d)!=before);},15);
        CHECK(forced);
        const QStringList runs2=calls_of(read_all(r.fake+"/calls.log"),"run");
        CHECK((runs2.size()==2)&&runs2[1].contains("--force")&&runs2[1].contains("_R_"+yd));
        CHECK(std::fabs(pppjob::day_status(r.results,d).result.sigma_enu[0]-0.0031)<1e-9);
        //(the Run column, its day still chosen, says what the run did. Waited
        //for: the button and the result file can come a moment before the
        //text; on 10 Dec, on a loaded mini PC, a check made at once failed
        //while three reruns passed)
        const bool finished_said=wait_for([&]{return !state->text().contains("Nothing has changed")&&state->text().startsWith("Finished at ")&&
                                            state->text().endsWith(" UTC: result written.");},10);
        if(!finished_said)std::printf("  the Run column said instead: %s\n",qPrintable(state->text()));
        CHECK(finished_said);
        CHECK(tab.run_panel()&&tab.run_panel()->isVisible());
        CHECK(wait_for([&]{return tab.console()->toPlainText().contains("processing "+pppjob::day_name(d)+" again anyway");},10));
        for(const char *v:{"FAKE_PPP_UNCHANGED","FAKE_PPP_WHEN","FAKE_PPP_WHY","FAKE_PPP_PAUSE"})qunsetenv(v);
    }
    //(the automatic re-processing: a day marked for the finals, whose run
    //finds nothing changed after all: kept, no --force, auto_tries at most)
    {
        const Rig r=rig("tab_skip_auto");
        const QDate a=today.addDays(-4);
        span_file(r.station,a,QTime(0,0),QTime(23,59,30));
        const QString ya=yyyyddd(a);
        const QString main_a=r.results+"/RESULT_"+ya+".json";
        write_file(main_a,result_json(at_point(a,"wum-nrt")));
        const QString before=read_all(main_a);
        write_file(r.fake+"/result_"+ya+".json",result_json(at_point(a,"wum-fin")));
        qputenv("FAKE_PPP_UNCHANGED",ya.toLocal8Bit());
        qputenv("FAKE_PPP_WHEN","2026-12-08T21:04:33Z");
        const QString points_file=tmp+"/tab_skip_auto_points/points.json";
        QDir().mkpath(QFileInfo(points_file).absolutePath());
        SurveyPoints pts(nullptr,points_file);
        PppTab tab(&pts);
        tab.resize(1366,700);
        tab.show();
        const bool ran=wait_for([&]{return count_of(read_all(r.fake+"/calls.log"),"run ")>=1;},20);
        CHECK(ran);
        pause_for(8);
        const QStringList runs=calls_of(read_all(r.fake+"/calls.log"),"run");
        bool forced=false;
        for(const QString &x:runs)forced|=x.contains("--force");
        std::printf("  automatic: %d run(s), each kept\n",(int)runs.size());
        CHECK(!runs.isEmpty()&&(runs.size()<=3)&&!forced);
        CHECK(read_all(main_a)==before);
        const QString log=tab.console()->toPlainText();
        CHECK(log.contains("again by itself")&&log.contains("nothing has changed since its result of"));
        for(const char *v:{"FAKE_PPP_UNCHANGED","FAKE_PPP_WHEN"})qunsetenv(v);
    }
}

static void test_no_recreate()
{
    const QString prog=pppjob::find_program();
    CHECK(prog.endsWith("/fake_bin/gnss_ppp"));
    if(!prog.endsWith("/fake_bin/gnss_ppp"))return;
    const Rig r=rig("tab_no_recreate");
    {
        QSettings st;
        st.setValue("ppp/auto_process",true);
        st.setValue("ppp/auto_upgrade",true);
    }
    const QDate today=QDateTime::currentDateTimeUtc().addSecs(18).date();
    const QDate g=today.addDays(-2);
    span_file(r.station,g,QTime(0,0),QTime(23,59,30));
    const QString yg=yyyyddd(g);
    Fake had=at_point(g,"wum-nrt");
    had.sp3="WUM0MGXNRT_"+yg+"0600_02D_05M_ORB.SP3";
    had.epochs=2000;
    write_file(r.results+"/RESULT_"+yg+".json",result_json(had));
    Fake newer=had;
    newer.sp3="WUM0MGXNRT_"+yg+"1800_02D_05M_ORB.SP3";
    newer.epochs=2879;
    write_file(r.fake+"/result_"+yg+".json",result_json(newer));
    qputenv("FAKE_PPP_CHECK",("@check set=wum-nrt run=WUM0MGXNRT_"+yg+"0600_02D_05M_ORB.SP3").toLocal8Bit());
    const QString points_file=tmp+"/tab_no_recreate_points/points.json";
    QDir().mkpath(QFileInfo(points_file).absolutePath());
    SurveyPoints pts(nullptr,points_file);
    {
        PppTab tab(&pts);
        tab.resize(1366,700);
        tab.show();
        QApplication::processEvents();
        QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
        QListWidget *list=tab.findChild<QListWidget*>("ppp_results_list");
        QLabel *note=tab.findChild<QLabel*>("ppp_day_note");
        CHECK(days&&list&&note);
        if(!days||!list||!note)return;
        for(int i=0;i<days->count();i++)if(days->item(i)->text().contains(g.toString("ddd d MMM yyyy")))days->setCurrentRow(i);
        QApplication::processEvents();
        CHECK(list->count()==1);
        bool seen=false;
        QString title,head,after;
        on_modal<DeleteResultsDialog>([&](DeleteResultsDialog *dlg)
        {
            title=dlg->windowTitle();
            after=dlg->after();
            QLabel *h=dlg->findChild<QLabel*>("ppp_delete_results_head");
            head=h?h->text():QString();
            dlg->accept();
        },&seen);
        QKeyEvent del(QEvent::KeyPress,Qt::Key_Delete,Qt::NoModifier);
        QApplication::sendEvent(list,&del);
        QApplication::processEvents();
        CHECK(seen);
        std::printf("the only result: %s | %s | %s\n",qPrintable(title),qPrintable(head),qPrintable(after));
        CHECK(title=="Delete a result");
        CHECK(head.startsWith("Move the only result for "));
        CHECK(after.startsWith("None will be left"));
        CHECK(!QFileInfo::exists(r.results+"/RESULT_"+yg+".json"));
        CHECK(pppdelete::deleted_runs(g).size()==1);
        //(the settings read again: a day that's over with no result starts at
        //once, but not this one; nor after the look a few seconds after the
        //start, which finds the deleted run still the newest)
        tab.reload_settings();
        pause_for(9);
        const QString calls=read_all(r.fake+"/calls.log");
        const QStringList checks=calls_of(calls,"check");
        CHECK(!checks.isEmpty()&&checks.join("\n").contains("_R_"+yg));
        CHECK(count_of(calls,"run ")==0);
        CHECK(pppjob::day_status(r.results,g).state==pppjob::DayState::NotYet);
        QPlainTextEdit *log=nullptr;
        for(QPlainTextEdit *x:tab.findChildren<QPlainTextEdit*>())log=x;
        const QString said=log?log->toPlainText():QString();
        std::printf("  the log: %s\n",qPrintable(said.split('\n').filter("by itself").join(" / ")));
        CHECK(said.contains("not processing "+pppjob::day_name(g)+" by itself: you deleted its results of"));
        QLabel *gone=tab.findChild<QLabel*>("ppp_deleted_note");
        CHECK(gone&&gone->isVisible()&&gone->text().startsWith("1 result deleted here; automatic runs won't remake it, and "
                                                               "none newer is out yet"));
        CHECK(gone&&gone->toolTip().startsWith("Deleted here: ")&&gone->toolTip().contains("None newer is out yet."));
    }
    //(a restart, a newer run out: processed by itself, the newer run's result)
    qputenv("FAKE_PPP_CHECK",("@check set=wum-nrt run=WUM0MGXNRT_"+yg+"1800_02D_05M_ORB.SP3").toLocal8Bit());
    {
        PppTab tab(&pts);
        tab.show();
        const bool done=wait_for([&]{return pppjob::day_status(r.results,g).state==pppjob::DayState::Processed;},25);
        CHECK(done);
        pause_for(1);
        CHECK(pppjob::day_status(r.results,g).result.sp3.contains(yg+"1800"));
        const QStringList runs=calls_of(read_all(r.fake+"/calls.log"),"run");
        CHECK((runs.size()==1)&&runs[0].contains("_R_"+yg));
        CHECK(pppdelete::deleted_runs(g).size()==1);
        std::printf("no automatic re-creation: the deleted 06:00 run's day left while it's the newest (%d run), run by "
                    "itself once the 18:00 run is out (%d run)\n",0,(int)runs.size());
    }
    qunsetenv("FAKE_PPP_CHECK");
}

//(10 Dec 2026, the user: "it says rapid now out but products near real
//time and when i click it again still doesn't say its using rapid": the
//Days list says what the check found, judged as the run judges it. A rapid
//set partly out (its marker, not its clocks) reads "rapid partly out (its
//clocks not yet; checked HH:MM UTC)", never "rapid now out", and the day
//isn't processed again for it; the mark an earlier look left goes when a
//look finds the set partly out; once it's whole, "rapid now out" and the
//day is processed again by itself on it)
static void test_partly_out()
{
    const QString prog=pppjob::find_program();
    CHECK(prog.endsWith("/fake_bin/gnss_ppp"));
    if(!prog.endsWith("/fake_bin/gnss_ppp"))return;
    const Rig r=rig("tab_partly_out");
    {
        QSettings st;
        st.setValue("ppp/auto_upgrade",false);
    }
    const QDate today=QDateTime::currentDateTimeUtc().addSecs(18).date();
    const QDate g=today.addDays(-2);
    span_file(r.station,g,QTime(0,0),QTime(23,59,30));
    const QString yg=yyyyddd(g);
    Fake had=at_point(g,"wum-nrt");
    had.sp3="WUM0MGXNRT_"+yg+"0000_02D_05M_ORB.SP3";
    had.epochs=2879;
    write_file(r.results+"/RESULT_"+yg+".json",result_json(had));
    Fake rap=had;
    rap.set="wum-rap";
    rap.sp3="WUM0MGXRAP_"+yg+"0000_01D_05M_ORB.SP3";
    write_file(r.fake+"/result_"+yg+".json",result_json(rap));
    const QString rap_line="@check set=wum-rap run=WUM0MGXRAP_"+yg+"0000_01D_01D_ERP.ERP";
    const QDateTime checked=QDateTime::currentDateTimeUtc();
    const QString partly_line="@check set=wum-nrt run=WUM0MGXNRT_"+yg+"0000_02D_01D_ERP.ERP partial=wum-rap "
                              "missing=CLK checked="+checked.toString("yyyy-MM-ddTHH:mm:ssZ");
    const QString partly_words="rapid partly out (its clocks not yet; checked "+checked.toString("HH:mm")+" UTC)";
    const QString points_file=tmp+"/tab_partly_out_points/points.json";
    QDir().mkpath(QFileInfo(points_file).absolutePath());
    SurveyPoints pts(nullptr,points_file);
    auto row=[&](QListWidget *days)
    {
        for(int i=0;i<days->count();i++)
            if(days->item(i)->text().contains(g.toString("ddd d MMM yyyy")))return days->item(i)->text();
        return QString();
    };
    {
        //(an earlier look took the rapid set for out: "rapid now out")
        qputenv("FAKE_PPP_CHECK",rap_line.toLocal8Bit());
        PppTab tab(&pts);
        tab.resize(1366,700);
        tab.show();
        QApplication::processEvents();
        QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
        CHECK(days);
        if(!days)return;
        CHECK(wait_for([&]{return row(days).contains("rapid now out");},20));
        //(the next hourly look finds it partly out: its clocks not yet. The
        //hourly timer is the tab's one-hour single shot, fired early)
        qputenv("FAKE_PPP_CHECK",partly_line.toLocal8Bit());
        QTimer *hourly=nullptr;
        for(QTimer *t:tab.findChildren<QTimer*>())
            if(t->isActive()&&t->isSingleShot()&&(t->interval()==3600*1000))hourly=t;
        CHECK(hourly);
        if(hourly)hourly->start(10);
        const bool partly=wait_for([&]{return row(days).contains(partly_words);},20);
        std::printf("partly out: the day's row reads \"%s\"\n",qPrintable(row(days).split('\n').join(" | ")));
        CHECK(partly);
        //(a picture of the Days list for the record, when asked for)
        if(!qEnvironmentVariableIsEmpty("PPP_PARTLY_SHOT"))days->grab().save(qEnvironmentVariable("PPP_PARTLY_SHOT"));
        CHECK(!row(days).contains("rapid now out"));
        //(Process again automatically on now: nothing to process the day
        //again for)
        {
            QSettings st;
            st.setValue("ppp/auto_upgrade",true);
        }
        tab.reload_settings();
        pause_for(4);
        CHECK(count_of(read_all(r.fake+"/calls.log"),"run ")==0);
        CHECK(pppjob::day_status(r.results,g).result.set=="wum-nrt");
        CHECK(row(days).contains(partly_words)&&!row(days).contains("rapid now out"));
    }
    {
        //(a restart, the rapid set whole by now: the look without downloads
        //says so, "rapid now out", and the day is processed again on it)
        qputenv("FAKE_PPP_CHECK",rap_line.toLocal8Bit());
        PppTab tab(&pts);
        tab.show();
        const bool done=wait_for([&]{return pppjob::day_status(r.results,g).result.set=="wum-rap";},30);
        CHECK(done);
        const QStringList runs=calls_of(read_all(r.fake+"/calls.log"),"run");
        CHECK((runs.size()==1)&&runs[0].contains("_R_"+yg));
        std::printf("partly out then whole: no run while the rapid set was partly out, %d run once it was whole "
                    "(the day now on %s)\n",(int)runs.size(),qPrintable(pppjob::day_status(r.results,g).result.set));
    }
    qunsetenv("FAKE_PPP_CHECK");
}
#endif

#ifdef Q_OS_UNIX
//(the Days page's Result panel, the scroll area's page: its widgets'
//height, the first's top to the last's bottom; and its width)
//(a label's words, the spaces that hold its phrases together as spaces)
static QStringList laid_out(const QString &text,const QFont &font,int width,QStringList *bad);
static QString words(const QLabel *l)
{
    return l?timescan::plain(l->text()):QString();
}

struct PanelSize
{
    QWidget *panel=nullptr;
    int width=0,height=0;
};
static PanelSize result_panel(PppTab &tab)
{
    PanelSize s;
    for(QGroupBox *g:tab.findChildren<QGroupBox*>())
        if(g->title()=="Result")
            s.panel=g;
    if(!s.panel)return s;
    int top=1<<30,bottom=-1;
    for(QWidget *w:s.panel->findChildren<QWidget*>(QString(),Qt::FindDirectChildrenOnly))
    {
        if(!w->isVisible()||w->isWindow())continue;
        top=qMin(top,w->geometry().top());
        bottom=qMax(bottom,w->geometry().bottom()+1);
    }
    s.width=s.panel->width();
    s.height=(bottom>top)?(bottom-top):0;
    return s;
}

//(the user's kind of day, 8 Dec 2026, in R: its daily file; two results,
//the best the day's own 00:00 run, fixed, with NZGD2000 and a geoid, the
//other the day before's 18:00 run, float; six deleted. LIB: the model the
//NZGD2000 is from)
static void users_day(const Rig &r,const gnss::DeformationModel &lib)
{
    const QDate d(2026,12,8);
    span_file(r.station,d,QTime(0,0),QTime(23,59,30));
    const QString yd=yyyyddd(d),yp=yyyyddd(d.addDays(-1));
    //(the best: the day's own 00:00 run, observing all of it, fixed; the
    //other the day before's 18:00 run, float)
    Fake best=at_point(d,"wum-nrt");
    best.sp3="WUM0MGXNRT_"+yd+"0000_02D_05M_ORB.SP3";
    best.epochs=2879;
    best.epoch=QDateTime(d,QTime(13,28),QTimeZone::utc());
    itrf_of(lib,best.epoch,0,0,0,best.xyz,best.nz_llh);
    best.nz=true;
    best.geoid=34.0;
    //(as the user's: the antenna phase centre, the station GNSS, the
    //inter-system biases, and their satellites)
    auto as_users=[](const Fake &f)
    {
        QJsonObject o=QJsonDocument::fromJson(result_json(f)).object();
        QJsonObject sol=o["solution"].toObject();
        sol["station"]="GNSS";
        o["solution"]=sol;
        QJsonObject ex=o["extra"].toObject();
        ex["frame"]="apc";
        ex["isb_galileo"]=9.834483;
        ex["isb_beidou"]=-14.701775;
        ex["system"]=QJsonObject{{"G",QJsonObject{{"satellites",10},{"observations",20412}}},
                                 {"E",QJsonObject{{"satellites",25},{"observations",41250}}},
                                 {"C",QJsonObject{{"satellites",21},{"observations",38870}}}};
        o["extra"]=ex;
        return QJsonDocument(o).toJson(QJsonDocument::Compact);
    };
    write_file(r.results+"/RESULT_"+yd+".json",as_users(best));
    Fake other=best;
    other.sp3="WUM0MGXNRT_"+yp+"1800_02D_05M_ORB.SP3";
    other.epochs=2100;
    other.ar="float";
    other.sigma[0]=0.012;
    other.sigma[1]=0.009;
    other.sigma[2]=0.03;
    write_file(r.results+"/RESULT_"+yd+"_wum-nrt_"+yp+"1800.json",as_users(other));
    //(six deleted here)
    {
        QVector<pppjob::DayResult> gone;
        for(const QString &run:{yp+"0000",yp+"0400",yp+"0600",yp+"1200",yd+"0400",yd+"0600"})
        {
            pppjob::DayResult x;
            x.result.set="wum-nrt";
            x.result.sp3="/cache/WUM0MGXNRT_"+run+"_02D_05M_ORB.SP3";
            gone<<x;
        }
        pppdelete::remember_deleted(d,gone);
    }
}

//(the reference: the user's RTK point, in NZGD2000, a few cm off the day's
//result)
static void users_reference(SurveyPoints &pts)
{
    SurveyPoint ref;
    ref.name="L1/L5 ours RTK";
    ref.datum="NZGD2000";
    double x=0,y=0,z=0;
    geodesy::enu_to_ecef(-0.012,0.034,-0.056,kPoint[0],kPoint[1],kPoint[2],x,y,z);
    geodesy::ecef_to_lla(x,y,z,ref.lat,ref.lon,ref.h);
    ref.utc="2026-12-02T00:00:00Z";
    ref.epoch=ref.utc;
    ref.mode=4;
    const int row=pts.add(ref);
    pts.set_reference(pts.list().value(row).id);
}

//the Result panel's size (9 Dec 2026, the user: "this uses too much vertical
//space"): a past day with two results, six deleted, its NZGD2000 and height
//above sea level, and a reference survey point a few centimetres off; at
//1920x1080 with the panel about 900 px wide (as the user's window has it)
//and a window about 1000 px wide, folded and unfolded. The panel's height
//is printed; pictures of the tab and of the whole panel when
//PPP_COMPACT_SHOT names a folder
static void test_compact_panel(const QString &model_root)
{
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(model_root,err));
    gnss::DeformationModel lib;
    std::string lerr;
    CHECK(lib.load(model_root.toStdString(),lerr));
    md->set_display(MapDatum::ShowNzgd2000,MapDatum::mjd_of(QDateTime(QDate(2026,12,9),QTime(12,0),QTimeZone::utc())));
    const Rig r=rig("tab_compact");
    {
        //(no look for products, nothing by itself)
        QSettings st;
        st.setValue("ppp/set","wum-nrt");
        st.setValue("ppp/auto_upgrade",false);
        st.remove("ppp_auto/hold_until");
    }
    const QDate d(2026,12,8);
    const QString yd=yyyyddd(d);
    users_day(r,lib);
    const QString points_file=tmp+"/tab_compact_points/points.json";
    QDir().mkpath(QFileInfo(points_file).absolutePath());
    SurveyPoints pts(nullptr,points_file);
    users_reference(pts);
    const QString shots=qEnvironmentVariable("PPP_COMPACT_SHOT");
    if(!shots.isEmpty())QDir().mkpath(shots);
    //(10 Dec 2026: the Run column hidden until a run, the Result column has
    //its width too, 1600 px at 1920; 500 in the narrow window)
    struct Size {int w,h;bool wide;const char *name;};
    const Size sizes[]={{1920,1080,true,"1920x1080"},{800,900,false,"800x900"}};
    for(const Size &s:sizes)
        for(bool open:{false,true})
        {
            QSettings().setValue("ppp_tab/results_open",open);
            PppTab tab(&pts);
            tab.resize(s.w,s.h);
            tab.show();
            QApplication::processEvents();
            QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
            CHECK(days&&(days->count()==1));
            if(!days||(days->count()!=1))return;
            days->setCurrentRow(0);
            for(int i=0;i<5;i++)QApplication::processEvents();
            const PanelSize p=result_panel(tab);
            CHECK(p.panel&&(p.height>0));
            if(!p.panel)return;
            std::printf("  the Result panel at %s, %s: %d px wide, %d px tall\n",s.name,open?"unfolded":"folded",
                        p.width,p.height);
            if(!shots.isEmpty())
            {
                const QString base=shots+"/"+s.name+(open?"_unfolded":"_folded");
                tab.grab().save(base+".png");
                p.panel->grab(QRect(0,0,p.panel->width(),qMax(p.height+8,1))).save(base+"_panel.png");
            }
            //(the pictures left of it, whatever the window)
            {
                QWidget *pl=tab.findChild<QWidget*>("ppp_plot"),*all=tab.findChild<QWidget*>("ppp_series_plot");
                CHECK(pl&&all&&(pl->width()>=200)&&(pl->height()>=150));
                const int left=p.panel->mapTo(&tab,QPoint(0,0)).x();
                if(pl)CHECK(pl->mapTo(&tab,QPoint(pl->width(),0)).x()<=left);
                if(all)CHECK(all->mapTo(&tab,QPoint(all->width(),0)).x()<=left);
                //(folded: the result's words no taller than 440 px)
                if(!open)CHECK(p.height<440);
                (void)s.wide;
            }
            auto label=[&](const char *name)->QLabel*
            {
                QLabel *l=tab.findChild<QLabel*>(name);
                CHECK(l);
                return l;
            };
            QListWidget *list=tab.findChild<QListWidget*>("ppp_results_list");
            QLabel *count=label("ppp_results_count"),*products=label("ppp_products"),*gone=label("ppp_deleted_note"),
                   *data=label("ppp_data"),*sats=label("ppp_satellites"),*ref=label("ppp_reference"),
                   *nz=label("ppp_default_head"),*dnote=label("ppp_datum_note"),*frame=label("ppp_frame");
            QWidget *plot=tab.findChild<QWidget*>("ppp_plot");
            if(!list||!count||!products||!gone||!data||!sats||!ref||!nz||!dnote||!frame||!plot)return;
            const QString best_run="Wuhan preliminary, the 8 Dec 00:00 UTC run (observed until 9 Dec 00:00 UTC)";
            if(!open)
            {
                //(folded: no list; the heading names the best, its row whole and
                //its files in the tooltip; the Products row not shown)
                std::printf("    heading: %s\n",qPrintable(count->text()));
                CHECK(!list->isVisible()&&(list->count()==2));
                CHECK(count->isVisible()&&count->text().startsWith("★ Best of 2: "+best_run)&&
                      !count->text().contains("click"));
                CHECK(count->toolTip().startsWith(list->item(0)->text())&&count->toolTip().contains(" across)")&&
                      count->toolTip().contains("Used: WUM0MGXNRT_"+yd+"0000_02D_05M_ORB.SP3, clk.CLK, erp.ERP"));
                CHECK(!products->isVisible());
            }
            else
            {
                CHECK(list->isVisible()&&(count->text()=="(all 2 results)"));
                CHECK(products->isVisible()&&(products->text()==best_run));
                //(as tall as its rows as they wrap: the last one whole, at
                //either width; until 9 Dec 2026 evening a row wrapped to a
                //fourth line was cut off)
                const QRect last=list->visualItemRect(list->item(list->count()-1));
                std::printf("    the list: %d px, its last row ends at %d of %d\n",list->height(),last.bottom(),
                            list->viewport()->height());
                CHECK(last.bottom()<list->viewport()->height());
            }
            //(the run and its files: the Products row's tooltip, until 9 Dec
            //2026 evening a "Used:" line)
            CHECK(products->toolTip().contains("named by when it starts")&&
                  products->toolTip().contains("Used: WUM0MGXNRT_"+yd+"0000_02D_05M_ORB.SP3")&&
                  products->toolTip().contains("/cache/clk.CLK"));
            //(the Data row: hours, span, epochs and arcs, as before)
            std::printf("    data: %s\n",qPrintable(data->text()));
            CHECK(words(data).startsWith("24.0 h used, ")&&words(data).contains("\n2879 epochs at 30 s, 98 of 100 satellite arcs"));
            //(the six deleted: one line, the runs in the tooltip)
            std::printf("    deleted: %s\n",qPrintable(gone->text()));
            CHECK(gone->isVisible()&&gone->text().startsWith("6 results deleted here; automatic runs won't remake them"));
            CHECK(gone->toolTip().startsWith("Deleted here: Wuhan preliminary, the 7 Dec 00:00 UTC run; ")&&
                  gone->toolTip().contains("the 8 Dec 06:00 UTC run")&&gone->toolTip().contains("won't make a deleted result again"));
            //(why NZGD2000 has no epoch: its heading's tooltip, no line under
            //the table)
            CHECK(nz->text()=="NZGD2000, no epoch");
            CHECK(nz->toolTip().startsWith("NZGD2000 coordinates don't move with time (reference epoch 2000.0)")&&
                  nz->toolTip().contains("from the 8 Dec 2026 13:28 UTC position"));
            CHECK(!dnote->isVisible());
            //(what the position is of: the table's corner, the day and station in its tooltip)
            CHECK((frame->text()=="Antenna phase centre")&&frame->toolTip().startsWith("8 Dec 2026 UTC, the antenna phase "
                                                                                   "centre, station GNSS\n"));
            //(the satellites, one line; the observations and the biases in its tooltip)
            std::printf("    satellites: %s\n",qPrintable(sats->text()));
            CHECK(words(sats)=="GPS 10 · Galileo 25 · BeiDou 21");
            CHECK(sats->toolTip().contains("Galileo: 25 satellites, 41250 observations")&&
                  sats->toolTip().contains("Receiver clock offsets from GPS (inter-system biases)"));
            //(the reference: E, N and U, and across, in view)
            std::printf("    reference: %s\n",qPrintable(ref->text()));
            CHECK(ref->isVisible()&&ref->text().startsWith("L1/L5 ours RTK: the result is E +0.012 m, N -0.034 m, U +0.056 m "
                                                           "from it (36.1 mm across), in NZGD2000."));
            CHECK(ref->toolTip().contains("one frame at one epoch"));
            //(every time UTC, local time only in brackets after one)
            const QStringList zones{"NZDT","NZST","UTC+13","UTC+12"};
            TimeShown::set_local_zone(QTimeZone("Pacific/Auckland"));
            for(bool local:{false,true})
            {
                TimeShown::set_local_too(local);
                QApplication::processEvents();
                int n=0;
                const QStringList bad=timescan::check(&tab,zones,&n);
                for(const QString &b:bad)std::fprintf(stderr,"  time rule (local time %s): %s\n",local?"on":"off",qPrintable(b));
                CHECK(bad.isEmpty()&&(n>100));
            }
            TimeShown::set_local_too(false);
            TimeShown::set_local_zone(QTimeZone());
            QApplication::processEvents();
        }
    QSettings().setValue("ppp_tab/results_open",false);
    md->set_display(MapDatum::ShowNzgd2000,MapDatum::mjd_of(QDateTime(QDate(2026,12,8),QTime(12,0),QTimeZone::utc())));
}
#endif

#ifdef Q_OS_UNIX
//(the size the PPP tab's page has in jgnss's main window maximised on a
//1280x720 screen at scale 1 under KDE: 720 less the panel (44 px) and the
//window's title bar (about 30), 1280x646; less the menu bar, the toolbar,
//the tabs and the status bar, 1280x478, as jgnss --shots --size 1280x646
//-style breeze prints it ("the tab's page"), 9 Dec 2026)
static const QSize kSmallPage(1280,478);

//(a folder copied, every file under it)
static void copy_tree(const QString &from,const QString &to)
{
    QDir src(from);
    for(const QFileInfo &fi:src.entryInfoList(QDir::Files|QDir::Dirs|QDir::NoDotAndDotDot))
    {
        const QString dest=to+"/"+fi.fileName();
        if(fi.isDir())copy_tree(fi.filePath(),dest);
        else
        {
            QDir().mkpath(to);
            QFile::remove(dest);
            QFile::copy(fi.filePath(),dest);
        }
    }
}

//(a widget whole in view: shown, and not cut off by the scroll area or
//anything else it's in)
static bool whole(QWidget *w)
{
    return w&&w->isVisible()&&(w->visibleRegion().boundingRect()==w->rect())&&(w->visibleRegion().rectCount()>=1);
}

//the PPP tab on a small screen (9 Dec 2026, the user, on the mini PC's HDMI
//screen, 1280x720 at scale 1: "the PPP menu doesn't fit vertically ... so I
//can't see the steps even when the details are not expanded"). The tab at
//the size the main window maximised there gives it (kSmallPage), the user's
//day after a run whose every step has its words (the stand-in gnss_ppp's
//@step lines, the long ones gnss_ppp writes): Process, Stop, the run's line
//and Details whole in view; Details open, every step a line high and
//reached by scrolling, the console under them. The two dividers (the
//pictures and the panel, the days and what's under them) kept in the
//settings. PPP_SMALL_SCREEN_SHOT=DIR:
//pictures, and the day's files in DIR/fixture (station, cache, points.json,
//gnss_gui.conf) for jgnss's own pictures of the main window
static void test_small_screen(const QString &model_root)
{
    const QString bin=tmp+"/fake_bin";
    write_file(bin+"/gnss_ppp",kFake);
    QFile::setPermissions(bin+"/gnss_ppp",QFileDevice::ReadOwner|QFileDevice::WriteOwner|QFileDevice::ExeOwner);
    if(!qEnvironmentVariable("PATH").startsWith(bin+":"))qputenv("PATH",(bin+":"+qEnvironmentVariable("PATH")).toLocal8Bit());
    if(pppjob::find_program()!=bin+"/gnss_ppp")
    {
        std::fprintf(stderr,"the stand-in gnss_ppp isn't the one found: the small screen's test skipped\n");
        CHECK(false);
        return;
    }
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(model_root,err));
    gnss::DeformationModel lib;
    std::string lerr;
    CHECK(lib.load(model_root.toStdString(),lerr));
    md->set_display(MapDatum::ShowNzgd2000,MapDatum::mjd_of(QDateTime(QDate(2026,12,9),QTime(12,0),QTimeZone::utc())));
    const Rig r=rig("tab_small");
    {
        QSettings st;
        st.setValue("ppp/set","wum-nrt");
        st.setValue("ppp/auto_upgrade",false);
        st.remove("ppp_auto/hold_until");
    }
    const QDate d(2026,12,8);
    const QString yd=yyyyddd(d);
    users_day(r,lib);
    const QString points_file=r.root+"/points.json";
    SurveyPoints pts(nullptr,points_file);
    users_reference(pts);
    //(the run: gnss_ppp's @step lines with the words they have on a day of
    //the user's, the longest each row gets)
    QFile::copy(r.results+"/RESULT_"+yd+".json",r.fake+"/result_"+yd+".json");
    const QString steps=r.fake+"/steps.txt";
    //(the values %-encoded as gnss_ppp writes them: a blank is %20)
    write_file(steps,QString("@step kind=atx state=cached\n"
                             "@step kind=gpt3 state=cached\n"
                             "@step kind=tier state=ok set=wum-nrt run=WUM0MGXNRT_YD0000_02D_05M_ORB.SP3 notout=wum-rap due=2026-12-10\n"
                             "@step kind=SP3 state=ok\n"
                             "@step kind=CLK state=ok\n"
                             "@step kind=ERP state=cached\n"
                             "@step kind=BIA state=missing\n"
                             "@step kind=read state=ok epochs=2879 note=the%20predicted%20part%20after%209%20Dec%2000:00%20UTC%20left%20out\n"
                             "@step kind=solve state=ok sigma0=1.021 iterations=3\n"
                             "@step kind=ar state=ok note=fixed:%2045%20of%2052%20narrow%20lanes,%20ratio%205.0\n"
                             "@step kind=datum state=ok note=NZGD2000\n").replace("YD",yd).toUtf8());
    qputenv("FAKE_PPP_STEPS",steps.toLocal8Bit());
    const QString shots=qEnvironmentVariable("PPP_SMALL_SCREEN_SHOT");
    if(!shots.isEmpty())QDir().mkpath(shots);
    //(the day's files for jgnss's own pictures, its settings beside them:
    //the day, its results and the model, before the run)
    if(!shots.isEmpty())
    {
        const QString fx=shots+"/fixture";
        QDir(fx).removeRecursively();
        copy_tree(r.station,fx+"/station");
        copy_tree(r.cache,fx+"/cache");
        //(the model, under the name the cache gives LINZ's: a folder, as the
        //map reads one)
        copy_tree(model_root,fx+"/cache/datum/nzgd2000_deformation_20180701_full.zip");
        QFile::copy(points_file,fx+"/points.json");
        QSettings out(fx+"/gnss_gui.conf",QSettings::IniFormat);
        out.clear();
        out.setValue("ppp/station_same",false);
        out.setValue("ppp/station_dir",fx+"/station");
        out.setValue("ppp/cache_dir",fx+"/cache");
        out.setValue("ppp/set","wum-nrt");
        out.setValue("ppp/auto_upgrade",false);
        out.setValue("ppp/auto_process",false);
        out.setValue("map/datum","nzgd2000");
        out.setValue("datums/auto_download",false);
        QSettings in;
        in.beginGroup("ppp_deleted");
        for(const QString &k:in.childKeys())out.setValue("ppp_deleted/"+k,in.value(k));
        in.endGroup();
        out.sync();
        std::printf("  the day's files for JGNSS: %s\n",qPrintable(fx));
    }
    QSettings().remove("ppp_tab/split");
    QSettings().remove("ppp_tab/side");
    QSettings().setValue("ppp_tab/run_open",false);
    QList<int> moved,moved_side;
    {
        PppTab tab(&pts);
        tab.resize(kSmallPage);
        tab.show();
        QApplication::processEvents();
        QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
        CHECK(days&&(days->count()==1));
        if(!days||(days->count()!=1))return;
        days->setCurrentRow(0);
        QPushButton *process=tab.findChild<QPushButton*>("ppp_process");
        CHECK(process&&process->isEnabled());
        if(!process)return;
        process->click();
        //(the run over: its last step's words, the file it wrote)
        QWidget *write_row=tab.findChild<QWidget*>("ppp_step_write");
        QLabel *written=write_row?write_row->findChild<QLabel*>("detail"):nullptr;
        CHECK(written);
        if(!written)return;
        CHECK(wait_for([&]{return process->isEnabled()&&(written->text()=="RESULT_"+yd+".json");},20));
        pause_for(0.5);
        QToolButton *details=tab.findChild<QToolButton*>("ppp_run_details");
        QScrollArea *panel=tab.findChild<QScrollArea*>("ppp_result_scroll");
        CHECK(details&&panel);
        if(!details||!panel)return;
        QList<QWidget*> rows;
        for(const char *k:{"atx","gpt3","tier","SP3","CLK","ERP","BIA","read","solve","ar","datum","write"})
        {
            QWidget *row=tab.findChild<QWidget*>(QString("ppp_step_")+k);
            CHECK(row);
            if(row)rows<<row;
        }
        if(rows.size()!=12)return;
        CHECK(!tab.findChild<QPushButton*>("ppp_settings"));
        for(bool open:{false,true})
        {
            details->setChecked(open);
            for(int i=0;i<5;i++)QApplication::processEvents();
            //(Process, Stop, the run's line and Details whole without
            //scrolling, open or not; the steps only when open)
            CHECK(whole(process)&&whole(tab.stop_button())&&whole(tab.run_state_label())&&whole(details));
            CHECK(panel->verticalScrollBar()->value()==0);
            int cut=0;
            for(QWidget *row:rows)
            {
                CHECK(row->isVisible()==open);
                if(!open)continue;
                if(!whole(row))cut++;
                panel->ensureWidgetVisible(row,0,0);
                CHECK(whole(row));
                panel->verticalScrollBar()->setValue(0);
                //(every step's words on one line, the whole in its tooltip)
                CHECK(row->height()<=qMax(16,row->fontMetrics().height())+6);
                for(QLabel *l:row->findChildren<QLabel*>())
                    if(!l->text().isEmpty()&&(l->objectName()=="detail"))CHECK(!l->toolTip().isEmpty());
            }
            if(open)CHECK(tab.console()->isVisible()&&(tab.console()->height()>=90));
            std::printf("  1280x720 (the tab %dx%d), Details %s: %d of the 12 steps need scrolling to; the tab's smallest %dx%d\n",
                        tab.width(),tab.height(),open?"open":"folded",cut,tab.minimumSizeHint().width(),tab.minimumSizeHint().height());
            CHECK((tab.minimumSizeHint().width()<=1280)&&(tab.minimumSizeHint().height()<=kSmallPage.height()));
            if(!shots.isEmpty())tab.grab().save(shots+(open?"/ppp_tab_1280x720_details_open.png":"/ppp_tab_1280x720.png"));
        }
        //(the panel narrower than the pictures; both dividers moved by the
        //user: kept)
        QSplitter *split=tab.findChild<QSplitter*>("ppp_split"),*side=tab.findChild<QSplitter*>("ppp_side");
        CHECK(split&&side&&(split->count()==2)&&(side->count()==2));
        if(!split||!side)return;
        const QList<int> sz=split->sizes();
        std::printf("  at 1280: the pictures %d px, the panel %d\n",sz.value(0),sz.value(1));
        CHECK((sz.value(0)>sz.value(1))&&(sz.value(1)>=400));
        split->setSizes({sz.value(0)-60,sz.value(1)+60});
        moved=split->sizes();
        emit split->splitterMoved(moved.value(0),1);
        side->setSizes({260,side->height()-260-side->handleWidth()});
        moved_side=side->sizes();
        emit side->splitterMoved(moved_side.value(0),1);
        details->setChecked(false);
    }
    {
        PppTab tab(&pts);
        tab.resize(kSmallPage);
        tab.show();
        for(int i=0;i<5;i++)QApplication::processEvents();
        QSplitter *split=tab.findChild<QSplitter*>("ppp_split"),*side=tab.findChild<QSplitter*>("ppp_side");
        CHECK(split&&side);
        if(split&&side)
        {
            const QList<int> a=split->sizes(),b=side->sizes();
            std::printf("  the dividers kept: %d, %d (moved to %d, %d); %d, %d (moved to %d, %d)\n",a.value(0),a.value(1),
                        moved.value(0),moved.value(1),b.value(0),b.value(1),moved_side.value(0),moved_side.value(1));
            CHECK(std::abs(a.value(1)-moved.value(1))<=3);
            CHECK(std::abs(b.value(0)-moved_side.value(0))<=3);
        }
    }
    QSettings().remove("ppp_tab/split");
    QSettings().remove("ppp_tab/side");
    qunsetenv("FAKE_PPP_STEPS");
    md->set_display(MapDatum::ShowNzgd2000,MapDatum::mjd_of(QDateTime(QDate(2026,12,8),QTime(12,0),QTimeZone::utc())));
}

//the Run column only when it's needed (10 Dec 2026, the user: "the run
//group box is only needed when actually running ... when the user clicks a
//different day ... it should hide ... That space ... would be better used
//for the results box"). The user's day (two results, the reference a few
//cm off), a day before it with a result and one with none whose run fails
//(its orbits not to be had). At the page's size on a 1280x720 screen:
//hidden at the start; shown while a run goes, titled with its day (UTC), a
//line saying the step it is at, Stop in view; kept when it ends while its
//day is chosen, saying what it did; hidden on another day, not back for a
//run that wrote its result; a failed run's back on its day with why (and
//the day's Result saying it). PPP_RUN_BOX_SHOT=DIR: pictures at
//1920x1080's page and 1280x720's
static void test_run_box(const QString &model_root)
{
    const QString bin=tmp+"/fake_bin";
    write_file(bin+"/gnss_ppp",kFake);
    QFile::setPermissions(bin+"/gnss_ppp",QFileDevice::ReadOwner|QFileDevice::WriteOwner|QFileDevice::ExeOwner);
    if(!qEnvironmentVariable("PATH").startsWith(bin+":"))qputenv("PATH",(bin+":"+qEnvironmentVariable("PATH")).toLocal8Bit());
    CHECK(pppjob::find_program()==bin+"/gnss_ppp");
    if(pppjob::find_program()!=bin+"/gnss_ppp")return;
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(model_root,err));
    gnss::DeformationModel lib;
    std::string lerr;
    CHECK(lib.load(model_root.toStdString(),lerr));
    md->set_display(MapDatum::ShowNzgd2000,MapDatum::mjd_of(QDateTime(QDate(2026,12,9),QTime(12,0),QTimeZone::utc())));
    const Rig r=rig("tab_run_box");
    {
        QSettings st;
        st.setValue("ppp/set","wum-nrt");
        st.setValue("ppp/auto_upgrade",false);
        st.remove("ppp_auto/hold_until");
    }
    const QDate d(2026,12,8),b(2026,12,7),f(2026,12,6);
    const QString yd=yyyyddd(d),yb=yyyyddd(b);
    users_day(r,lib);
    QFile::copy(r.results+"/RESULT_"+yd+".json",r.fake+"/result_"+yd+".json");
    span_file(r.station,b,QTime(0,0),QTime(23,59,30));
    write_file(r.results+"/RESULT_"+yb+".json",result_json(at_point(b,"wum-nrt")));
    write_file(r.fake+"/result_"+yb+".json",result_json(at_point(b,"wum-nrt")));
    //(f: no result, and its run finds no orbits)
    span_file(r.station,f,QTime(0,0),QTime(23,59,30));
    const QString fail_steps=r.fake+"/fail_steps.txt";
    write_file(fail_steps,"@step kind=atx state=cached\n@step kind=gpt3 state=cached\n"
                          "@step kind=tier state=ok set=wum-nrt\n@step kind=SP3 state=missing\n");
    const QString points_file=r.root+"/points.json";
    SurveyPoints pts(nullptr,points_file);
    users_reference(pts);
    const QString shots=qEnvironmentVariable("PPP_RUN_BOX_SHOT");
    if(!shots.isEmpty())QDir().mkpath(shots);
    //(the tab's page in jgnss's window maximised: 1280x720's (kSmallPage)
    //and 1920x1080's, 360 px taller)
    const QSize big(1920,kSmallPage.height()+360);
    PppTab tab(&pts);
    tab.resize(kSmallPage);
    tab.show();
    for(int i=0;i<5;i++)QApplication::processEvents();
    QGroupBox *box=tab.run_panel();
    QPushButton *stop=tab.stop_button();
    QPushButton *process=tab.findChild<QPushButton*>("ppp_process");
    QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
    QLabel *state=tab.run_state_label();
    QLabel *solution=tab.findChild<QLabel*>("ppp_solution");
    CHECK(box&&stop&&process&&days&&state&&solution&&(days->count()==3));
    if(!box||!stop||!process||!days||!state||!solution||(days->count()!=3))return;
    auto settle=[]{for(int i=0;i<5;i++)QApplication::processEvents();pause_for(0.1);};
    auto choose=[&](const QDate &x)
    {
        for(int i=0;i<days->count();i++)if(days->item(i)->text().contains(x.toString("ddd d MMM yyyy")))days->setCurrentRow(i);
        settle();
    };
    auto shot=[&](const QString &name)
    {
        if(shots.isEmpty())return;
        for(const QSize &sz:{big,kSmallPage})
        {
            tab.resize(sz);
            settle();
            tab.grab().save(QString("%1/%2_%3.png").arg(shots,name,(sz==big)?QString("1920x1080"):QString("1280x720")));
        }
        tab.resize(kSmallPage);
        settle();
    };
    //1: at the start: hidden; no Settings... button (10 Dec 2026); Days 290
    //px, Result the rest, its plot beside the table, square, in the view
    choose(d);
    CHECK(!box->isVisible());
    CHECK(whole(process)&&!tab.findChild<QPushButton*>("ppp_settings"));
    {
        QLabel *summary=tab.findChild<QLabel*>("ppp_settings_summary");
        CHECK(summary&&whole(summary)&&summary->text().startsWith("Products: Wuhan preliminary · signals: ")&&
              summary->toolTip().contains("Products kept in "));
    }
    shot("result_run_hidden");
    //2: a run of the day: shown, titled with it, Stop in view while it goes
    qputenv("FAKE_PPP_PAUSE","2");
    process->click();
    CHECK(wait_for([&]{return box->isVisible()&&stop->isEnabled();},5));
    std::printf("  while it runs: \"%s\"; %s\n",qPrintable(box->title()),qPrintable(state->text()));
    CHECK(box->title()=="Run: "+pppjob::day_name(d));
    CHECK(whole(stop));
    CHECK(whole(state)&&!state->text().contains("process ")&&state->text().contains(" s"));
    shot("mid_run");
    //3: it ends: kept while the day is chosen, saying what it did
    CHECK(wait_for([&]{return process->isEnabled()&&state->text().startsWith("Finished at ");},15));
    qunsetenv("FAKE_PPP_PAUSE");
    settle();
    std::printf("  ended: %s\n",qPrintable(state->text()));
    CHECK(box->isVisible());
    //4: another day: hidden; back: not again, its result written
    choose(b);
    CHECK(!box->isVisible());
    choose(d);
    CHECK(!box->isVisible());
    //5: a run that fails: kept on its day, why said there and in its
    //Result; hidden on another day; back on its own
    choose(f);
    CHECK(!box->isVisible());
    CHECK(solution->text().contains("is not processed yet"));
    qputenv("FAKE_PPP_STEPS",fail_steps.toLocal8Bit());
    process->click();
    CHECK(wait_for([&]{return process->isEnabled()&&state->text().startsWith("Failed at ");},15));
    qunsetenv("FAKE_PPP_STEPS");
    settle();
    std::printf("  failed: %s\n  its Result: %s\n",qPrintable(state->text()),qPrintable(solution->text()));
    CHECK(box->isVisible()&&(box->title()=="Run: "+pppjob::day_name(f)));
    CHECK(state->text().contains(" UTC: Orbits (SP3): not available (the run stops). No result was written"));
    CHECK(solution->text()=="The last run for "+pppjob::day_short(f)+" failed: Orbits (SP3): not available (the run "
                            "stops). No result was written.");
    shot("failed_run");
    choose(d);
    CHECK(!box->isVisible());
    choose(f);
    CHECK(box->isVisible()&&state->text().startsWith("Failed at "));
    //(the times by the rule, with the failed run's)
    {
        int n=0;
        const QStringList bad=timescan::check(&tab,{"NZDT","NZST","UTC+13","UTC+12"},&n);
        for(const QString &x:bad)std::fprintf(stderr,"  time rule: %s\n",qPrintable(x));
        CHECK(bad.isEmpty());
    }
    choose(d);
    CHECK(!box->isVisible());
    std::printf("the run's box: hidden at the start and on other days, shown while a run goes and on its day after; "
                "a failed run's back on its day\n");
    md->set_display(MapDatum::ShowNzgd2000,MapDatum::mjd_of(QDateTime(QDate(2026,12,8),QTime(12,0),QTimeZone::utc())));
}

//(a label's words on one line at its width: not wrapped)
static bool on_one_line(const QLabel *l)
{
    if(!l)return false;
    const QString t=timescan::plain(l->text());
    if(t.isEmpty())return true;
    if(t.contains('\n'))return false;
    return QFontMetrics(l->font()).horizontalAdvance(t)<=l->contentsRect().width()+1;
}

//the Result column tidied (10 Dec 2026, the user on Windows, the column
//about 1500 px wide, Run hidden: "this is a bit messy this layout... it says
//"in the middle of the" then seems to split on new line splitting the text.
//Clicking details does nothing"). The user's day at the user's width,
//1920x1080's page and 1280x720's, the results folded and unfolded: no
//phrase of the table split over two lines; the arrow opening a note under
//the deleted line that lists the runs and the rule, and closing it again,
//kept for the next start. PPP_RESULT_TIDY_SHOT=DIR: pictures with the note
//closed and open, named by the style
static void test_result_tidy(const QString &model_root)
{
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(model_root,err));
    gnss::DeformationModel lib;
    std::string lerr;
    CHECK(lib.load(model_root.toStdString(),lerr));
    md->set_display(MapDatum::ShowNzgd2000,MapDatum::mjd_of(QDateTime(QDate(2026,12,9),QTime(12,0),QTimeZone::utc())));
    const Rig r=rig("tab_tidy");
    {
        QSettings st;
        st.setValue("ppp/set","wum-nrt");
        st.setValue("ppp/auto_upgrade",false);
        st.remove("ppp_auto/hold_until");
        st.setValue("ppp_tab/deleted_open",false);
    }
    users_day(r,lib);
    SurveyPoints pts(nullptr,r.root+"/points.json");
    users_reference(pts);
    const QString shots=qEnvironmentVariable("PPP_RESULT_TIDY_SHOT");
    if(!shots.isEmpty())QDir().mkpath(shots);
    const QString style=QApplication::style()->name().toLower();
    auto settle=[]{for(int i=0;i<6;i++)QApplication::processEvents();pause_for(0.05);for(int i=0;i<4;i++)QApplication::processEvents();};
    //(the tab's page: the user's, its Result column about 1500 px; jgnss
    //maximised on 1920x1080; on 1280x720 (kSmallPage))
    struct Size {QSize page;const char *name;};
    const Size sizes[]={{QSize(1810,kSmallPage.height()+300),"users"},{QSize(1920,kSmallPage.height()+360),"1920x1080"},
                        {kSmallPage,"1280x720"}};
    for(const Size &s:sizes)
        for(bool open:{false,true})
        {
            QSettings().setValue("ppp_tab/results_open",open);
            QSettings().setValue("ppp_tab/deleted_open",false);
            PppTab tab(&pts);
            tab.resize(s.page);
            tab.show();
            settle();
            QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
            CHECK(days&&(days->count()==1));
            if(!days||(days->count()!=1))return;
            days->setCurrentRow(0);
            settle();
            QScrollArea *rs=tab.findChild<QScrollArea*>("ppp_result_scroll");
            QWidget *table=tab.findChild<QWidget*>("ppp_table");
            QLabel *gone=tab.findChild<QLabel*>("ppp_deleted_note");
            QLabel *more=tab.findChild<QLabel*>("ppp_deleted_details");
            QToolButton *fold=tab.findChild<QToolButton*>("ppp_deleted_fold");
            QLabel *ih=tab.findChild<QLabel*>("ppp_itrf_head");
            CHECK(rs&&table&&gone&&more&&fold&&ih);
            if(!rs||!table||!gone||!more||!fold||!ih)return;
            const QString name=QString("%1 %2").arg(s.name,open?"unfolded":"folded");
            //(no phrase of the table's split over two lines (10 Dec 2026, the
            //user: "it says "in the middle of the" then seems to split on new
            //line"): a line breaks only between them, where it was meant to)
            auto lines_whole=[&](const char *when)
            {
                int n=0;
                for(QLabel *l:table->findChildren<QLabel*>())
                {
                    if(!l->isVisible()||l->text().isEmpty()||(l->objectName()=="ppp_datum_note")||(l->objectName()=="ppp_frame"))continue;
                    n++;
                    QStringList bad;
                    laid_out(l->text(),l->font(),l->contentsRect().width()+1,&bad);
                    for(const QString &b:bad)std::fprintf(stderr,"  %s, %s: %s\n",qPrintable(name),when,qPrintable(b));
                    CHECK(bad.isEmpty());
                }
                CHECK(n>=18);
            };
            auto shot=[&](const char *what)
            {
                if(shots.isEmpty())return;
                tab.grab().save(QString("%1/%2_%3_%4_%5.png").arg(shots,s.name,open?"unfolded":"folded",what,style));
            };
            //1: folded: the line, no link (the user, 10 Dec 2026 evening: "the
            //arrow to expand it and hide it are enough"), no note
            std::printf("  %s: %s\n",qPrintable(name),qPrintable(timescan::plain(gone->text())));
            CHECK(gone->isVisible()&&gone->text().startsWith("6 results deleted here; automatic runs won't remake them")&&
                  !gone->text().contains("details")&&!gone->text().contains("<a "));
            CHECK(!more->isVisible()&&fold->isVisible()&&!fold->isChecked()&&(fold->arrowType()==Qt::RightArrow));
            lines_whole("details closed");
            shot("details_closed");
            //2: the arrow clicked: the note under the line, in view, a run a
            //line and the rule; the arrow down, the line unchanged
            fold->click();
            settle();
            std::printf("  the note: %s\n",qPrintable(QString(more->text()).replace('\n'," | ")));
            rs->ensureWidgetVisible(more,0,0);
            settle();
            CHECK(more->isVisible());
            CHECK(more->text().startsWith("Deleted here:\n· Wuhan preliminary, the 7 Dec 00:00 UTC run\n· ")&&
                  (more->text().count("\n· ")==6)&&more->text().contains("the 8 Dec 06:00 UTC run\n\n")&&
                  more->text().contains("won't make a deleted result again"));
            //(under the line, in from its arrow: under its words)
            {
                const QPoint mt=more->mapTo(rs->widget(),QPoint(0,0)),gt=gone->mapTo(rs->widget(),QPoint(0,0));
                CHECK((mt.y()>=gt.y()+gone->height())&&(std::abs(mt.x()-gt.x())<=4));
                //(no wider than about 120 characters: no wide empty box)
                CHECK(more->width()<=QFontMetrics(more->font()).averageCharWidth()*120);
            }
            CHECK(gone->text().startsWith("6 results deleted here; automatic runs won't remake them")&&!gone->text().contains("details"));
            CHECK(fold->isChecked()&&(fold->arrowType()==Qt::DownArrow));
            CHECK(QSettings().value("ppp_tab/deleted_open").toBool());
            lines_whole("details open");
            shot("details_open");
            if(!open&&(s.page!=QSize(1920,kSmallPage.height()+360)))
            {
                //(the time rule over it all, the note open, local time on and
                //off; local time on, every line on one line at the user's
                //width; at 1280x720 the Data row, its span in local time too,
                //wraps: about 680 px with 650 beside the plot's least)
                TimeShown::set_local_zone(QTimeZone("Pacific/Auckland"));
                for(bool local:{false,true})
                {
                    TimeShown::set_local_too(local);
                    settle();
                    int n=0;
                    const QStringList bad=timescan::check(&tab,{"NZDT","NZST","UTC+13","UTC+12"},&n);
                    for(const QString &b:bad)std::fprintf(stderr,"  time rule (local time %s): %s\n",local?"on":"off",qPrintable(b));
                    CHECK(bad.isEmpty()&&(n>100));
                    //(no cm either, the reference compared (unitscan.h))
                    const QStringList cm=unitscan::check(&tab,&n);
                    for(const QString &b:cm)std::fprintf(stderr,"  a cm unit: %s\n",qPrintable(b));
                    CHECK(cm.isEmpty()&&(n>100));
                    //(local time on: the heading longer, still one line)
                    if(!local)lines_whole("local time off");
                }
                TimeShown::set_local_too(false);
                TimeShown::set_local_zone(QTimeZone());
                settle();
            }
            //3: the arrow again: gone; a click on the line's words opens and
            //closes it too, as the Results heading's words do
            fold->click();
            settle();
            CHECK(!more->isVisible()&&!fold->isChecked()&&(fold->arrowType()==Qt::RightArrow));
            auto click_words=[&]
            {
                const QPointF at(4,gone->height()/2.0);
                QMouseEvent press(QEvent::MouseButtonPress,at,gone->mapToGlobal(at),Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
                QMouseEvent release(QEvent::MouseButtonRelease,at,gone->mapToGlobal(at),Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
                QApplication::sendEvent(gone,&press);
                QApplication::sendEvent(gone,&release);
                settle();
            };
            click_words();
            CHECK(more->isVisible()&&fold->isChecked()&&(fold->arrowType()==Qt::DownArrow));
            click_words();
            CHECK(!more->isVisible()&&!fold->isChecked());
            fold->click();
            settle();
            CHECK(more->isVisible());
            fold->click();
            settle();
            CHECK(!more->isVisible()&&!QSettings().value("ppp_tab/deleted_open").toBool());
        }
    //(kept: open, the next start shows it open)
    QSettings().setValue("ppp_tab/results_open",false);
    QSettings().setValue("ppp_tab/deleted_open",true);
    {
        PppTab tab(&pts);
        tab.resize(kSmallPage);
        tab.show();
        settle();
        QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
        if(days)days->setCurrentRow(0);
        settle();
        QLabel *more=tab.findChild<QLabel*>("ppp_deleted_details");
        CHECK(more&&more->isVisible());
    }
    QSettings().setValue("ppp_tab/deleted_open",false);
    std::printf("the Result: no phrase split over two lines, \"details\" opening and closing a note under the deleted line\n");
    md->set_display(MapDatum::ShowNzgd2000,MapDatum::mjd_of(QDateTime(QDate(2026,12,8),QTime(12,0),QTimeZone::utc())));
}

//(TEXT as the list lays it out, glued (phrasewrap.h), in FONT at WIDTH: its
//lines; BAD: the breaks that aren't between whole phrases (not at a line's
//own end, not after "·", ",", ";" or ":" nor before a bracket), and lines
//wider than WIDTH (cut short when drawn))
static QStringList laid_out(const QString &text,const QFont &font,int width,QStringList *bad)
{
    QString g=text;
    g.replace('\n',QChar::LineSeparator);
    QTextLayout lay(g,font);
    QTextOption o;
    o.setWrapMode(QTextOption::WordWrap);
    lay.setTextOption(o);
    QStringList lines;
    lay.beginLayout();
    for(;;)
    {
        QTextLine l=lay.createLine();
        if(!l.isValid())break;
        l.setLineWidth(width);
        const int from=l.textStart(),to=from+l.textLength();
        QString shown=g.mid(from,to-from);
        shown.remove(QChar(0x2060));
        shown.replace(QChar(0x00A0),' ').replace(QChar::LineSeparator,' ');
        lines<<shown.trimmed();
        if(l.naturalTextWidth()>width+0.5)*bad<<QString("wider than %1 px: \"%2\"").arg(width).arg(lines.last());
        //(where it broke: its end, an explicit line's end, or a space after a
        //separator or before a bracket)
        if((to>=g.size())||(g[to-1]==QChar::LineSeparator))continue;
        const bool space=(g[to-1]==' ');
        const QChar before=(to>=2)?g[to-2]:QChar(),after=g[to];
        const bool phrase=space&&((before==QChar(0x00B7))||(before==',')||(before==';')||(before==':')||(after=='('));
        if(!phrase)*bad<<QString("split mid-phrase: \"%1\" | \"%2\"").arg(lines.last(),g.mid(to,20).replace(QChar(0x00A0),' '));
    }
    lay.endLayout();
    return lines;
}

//the user, 10 Dec 2026, on Windows: "can you make it so when i click on
//results it doesn't move to the right when i expand it?" and "wrapped
//things here are confusing eg "used" and "rapid" on different lines". At
//1920x1080's page and 1280x720's: the Result heading at the same place
//folded and unfolded (a day of one result, its line beside the heading gone
//unfolded, which centred the heading; a day of three), at the column's
//left. The Days list a line a fact ("18.5 h · processed 06:51 UTC",
//"wum-nrt, 18.1 h used", "near-real-time; rapid due about ...", "final due
//about ..."), and every line as the list lays it out at its default width
//and at its narrowest (the divider dragged all the way) breaks only between
//whole phrases and fits. No cm anywhere on the tab (unitscan.h).
//PPP_HEADING_SHOT=DIR: pictures named by size, style and fold
static void test_heading_and_days()
{
    const Rig r=rig("tab_heading_days");
    {
        QSettings st;
        st.setValue("ppp/set","wum-nrt");
        st.setValue("ppp/auto_upgrade",false);
        st.remove("ppp_auto/hold_until");
    }
    const QDate today=QDateTime::currentDateTimeUtc().addSecs(18).date();
    const QDate one=today.addDays(-2),three=today.addDays(-3),rap=today.addDays(-6);
    for(const QDate &d:{one,three,rap})span_file(r.station,d,QTime(0,0),QTime(18,30,0));
    auto put=[&](const QDate &d,const QString &set,const QString &sp3,const QString &name,qint64 epochs)
    {
        Fake f=at_point(d,set);
        f.sp3=sp3;
        f.epochs=epochs;
        write_file(r.results+"/"+name,result_json(f));
    };
    const QString y1=yyyyddd(one),y3=yyyyddd(three),yr=yyyyddd(rap),y3p=yyyyddd(three.addDays(-1));
    put(one,"wum-nrt","WUM0MGXNRT_"+y1+"0000_02D_05M_ORB.SP3","RESULT_"+y1+".json",2172);
    put(three,"wum-nrt","WUM0MGXNRT_"+y3+"0000_02D_05M_ORB.SP3","RESULT_"+y3+".json",2172);
    put(three,"wum-nrt","WUM0MGXNRT_"+y3p+"1800_02D_05M_ORB.SP3","RESULT_"+y3+"_wum-nrt_"+y3p+"1800.json",1500);
    put(three,"wum-nrt","WUM0MGXNRT_"+y3p+"1200_02D_05M_ORB.SP3","RESULT_"+y3+"_wum-nrt_"+y3p+"1200.json",800);
    put(rap,"wum-rap","WUM0MGXRAP_"+yr+"0000_01D_05M_ORB.SP3","RESULT_"+yr+".json",2172);
    SurveyPoints pts(nullptr,r.root+"/points.json");
    const QString shots=qEnvironmentVariable("PPP_HEADING_SHOT");
    if(!shots.isEmpty())QDir().mkpath(shots);
    const QString style=QApplication::style()->name().toLower();
    auto settle=[]{for(int i=0;i<6;i++)QApplication::processEvents();pause_for(0.05);for(int i=0;i<4;i++)QApplication::processEvents();};
    struct Size {QSize page;const char *name;};
    const Size sizes[]={{QSize(1920,kSmallPage.height()+360),"1920x1080"},{kSmallPage,"1280x720"}};
    for(const Size &s:sizes)
    {
        QSettings().setValue("ppp_tab/results_open",false);
        PppTab tab(&pts);
        tab.resize(s.page);
        tab.show();
        settle();
        QListWidget *days=tab.findChild<QListWidget*>("ppp_days");
        QToolButton *head=tab.findChild<QToolButton*>("ppp_results_title");
        QLabel *count=tab.findChild<QLabel*>("ppp_results_count");
        QScrollArea *rs=tab.findChild<QScrollArea*>("ppp_result_scroll");
        QSplitter *cols=tab.findChild<QSplitter*>("ppp_split");
        CHECK(days&&head&&count&&rs&&cols&&(days->count()==3));
        if(!days||!head||!count||!rs||!cols||(days->count()!=3))return;
        auto row_of=[&](const QDate &x)
        {
            for(int i=0;i<days->count();i++)if(days->item(i)->text().contains(x.toString("ddd d MMM yyyy")))return i;
            return -1;
        };
        //1: the heading where it was, folded and unfolded
        for(const QDate &d:{one,three})
        {
            days->setCurrentRow(row_of(d));
            settle();
            if(head->isChecked())head->click();
            settle();
            const QPoint folded=head->mapTo(&tab,QPoint(0,0));
            const QPoint in_panel=head->mapTo(rs->widget(),QPoint(0,0));
            const bool beside_folded=count->isVisible();
            if(!shots.isEmpty())tab.grab().save(QString("%1/%2_%3_%4_folded.png").arg(shots,s.name,(d==one)?"one":"three",style));
            head->click();
            settle();
            CHECK(head->isChecked()&&(head->arrowType()==Qt::DownArrow));
            const QPoint unfolded=head->mapTo(&tab,QPoint(0,0));
            if(!shots.isEmpty())tab.grab().save(QString("%1/%2_%3_%4_unfolded.png").arg(shots,s.name,(d==one)?"one":"three",style));
            std::printf("  %s, a day of %s: the heading at (%d,%d) folded (its line %s), (%d,%d) unfolded (%s)\n",s.name,
                        (d==one)?"one result":"three",folded.x(),folded.y(),beside_folded?"shown":"hidden",
                        unfolded.x(),unfolded.y(),count->isVisible()?qPrintable(timescan::plain(count->text())):"nothing beside it");
            CHECK(folded==unfolded);
            CHECK(in_panel.x()<=16);
            head->click();
            settle();
            CHECK(!head->isChecked()&&(head->mapTo(&tab,QPoint(0,0))==folded));
        }
        //2: the Days list, a line a fact
        {
            const QStringList l=days->item(row_of(one))->text().split('\n');
            std::printf("  %s, the Days list: %s\n",s.name,qPrintable(QStringList(l).join(" | ")));
            CHECK((l.size()==3)&&(l.value(0)=="✓ "+pppjob::day_name(one)));
            CHECK(l.value(1).startsWith("18.5 h · processed ")&&l.value(1).endsWith(" UTC · Preliminary, 18.1 h used"));
            CHECK(l.value(2).startsWith("rapid due about ")&&l.value(2).contains(" UTC; final due about ")&&l.value(2).endsWith(" UTC"));
            const QStringList m=days->item(row_of(rap))->text().split('\n');
            CHECK((m.size()==3)&&m.value(1).endsWith(" UTC · Rapid, 18.1 h used")&&m.value(2).startsWith("final due about "));
        }
        //2b: every other day shaded (the user, 10 Dec 2026: "can you make it
        //so rows have a slight different shade to make it more clear what
        //row is what?"), drawn so in this style; the chosen one still
        //stands out from both
        {
            CHECK(days->alternatingRowColors());
            const QColor base=days->palette().color(QPalette::Base),alt=days->palette().color(QPalette::AlternateBase);
            CHECK(alt==look::alternate_shade(QApplication::palette(days)));
            const int chosen=row_of(rap);
            days->setCurrentRow(chosen);
            //(every row in view: 1280x720's list shows two)
            days->setMinimumHeight(600);
            settle();
            days->scrollToTop();
            settle();
            const QImage img=days->viewport()->grab().toImage();
            if(!shots.isEmpty())days->grab().save(QString("%1/%2_days_shaded_%3.png").arg(shots,s.name,style));
            days->setMinimumHeight(0);
            //(its top right corner: above its words)
            auto row_colour=[&](int row)
            {
                const QRect r=days->visualItemRect(days->item(row));
                return QColor(img.pixel(qMax(0,r.right()-2),r.top()+1));
            };
            auto apart=[](const QColor &a,const QColor &b)
            {
                return std::abs(a.red()-b.red())+std::abs(a.green()-b.green())+std::abs(a.blue()-b.blue());
            };
            QStringList seen;
            bool even=false,odd=false;
            const QColor c=row_colour(chosen);
            for(int i=0;i<days->count();i++)
            {
                const QColor x=row_colour(i);
                seen<<x.name()+((i==chosen)?QString(" (chosen)"):QString());
                if(i==chosen)continue;
                //(the first row plain, the next shaded, and so on; the chosen
                //one apart from both)
                CHECK(apart(x,(i%2)?alt:base)<=3);
                CHECK(apart(x,c)>=40);
                ((i%2)?odd:even)=true;
            }
            std::printf("  %s, %s: the rows %s; base %s, shade %s\n",s.name,qPrintable(style),qPrintable(seen.join(", ")),
                        qPrintable(base.name()),qPrintable(alt.name()));
            CHECK(even&&odd&&(apart(base,alt)>=24));
            settle();
        }
        //3: each line broken only between whole phrases, at the default width
        //and at the narrowest
        auto phrases_whole=[&](const char *when)
        {
            const int margin=days->style()->pixelMetric(QStyle::PM_FocusFrameHMargin,nullptr,days)+1;
            const int w=days->viewport()->width()-2*days->spacing()-2*margin;
            int lines=0;
            QStringList bad;
            for(int i=0;i<days->count();i++)
            {
                const QStringList l=laid_out(phrasewrap::glue(days->item(i)->text()),days->font(),w,&bad);
                lines+=l.size();
                if(i==row_of(one))std::printf("  %s, %s (%d px for the words): %s\n",s.name,when,w,qPrintable(l.join(" | ")));
            }
            for(const QString &b:bad)std::fprintf(stderr,"  %s, %s: %s\n",s.name,when,qPrintable(b));
            CHECK(bad.isEmpty()&&(lines>=2*days->count()+2));
            if(!shots.isEmpty())
                days->grab().save(QString("%1/%2_days_%3_%4.png").arg(shots,s.name,when,style));
        };
        phrases_whole("default");
        cols->setSizes({9000,1});
        settle();
        std::printf("  %s: the Days column at its narrowest, %d px (the list %d)\n",s.name,cols->widget(1)->width(),days->width());
        CHECK(cols->widget(1)->width()<=460);
        phrases_whole("narrowest");
        //(and the check sees a split: the words as they were, unglued, at a
        //width that splits "rapid due about")
        {
            QStringList bad;
            laid_out("near-real-time; rapid due about 12 Dec UTC",days->font(),
                     QFontMetrics(days->font()).horizontalAdvance("near-real-time; rapid due")+4,&bad);
            CHECK(!bad.isEmpty());
            bad.clear();
            laid_out(phrasewrap::glue("near-real-time; rapid due about 12 Dec UTC"),days->font(),
                     QFontMetrics(days->font()).horizontalAdvance("near-real-time; rapid due about 12 Dec UTC")-10,&bad);
            CHECK(bad.isEmpty());
        }
        //4: no cm on the tab (unitscan.h), a day's results unfolded
        days->setCurrentRow(row_of(three));
        head->click();
        settle();
        int n=0;
        const QStringList cm=unitscan::check(&tab,&n);
        for(const QString &b:cm)std::fprintf(stderr,"  %s: a cm unit: %s\n",s.name,qPrintable(b));
        CHECK(cm.isEmpty()&&(n>100));
        head->click();
        settle();
    }
    QSettings().setValue("ppp_tab/results_open",false);
    std::printf("the Result heading still, folded and unfolded; the Days list a line a fact, wrapped only between "
                "whole phrases; no cm on the tab\n");
}
#endif

//(a second jgnss window: a second start opens one, the user's choice of
//9 Dec. It shares the settings with the first, where each one's started
//program's number is kept. One another window started, still running:
//seen, never started beside it (said plainly, with its number); its number
//kept when this window's own ends; once it's gone this one can start. A
//stand-in "gnss_receiver" that sleeps)
static void test_two_windows()
{
#ifdef Q_OS_LINUX
    auto wait_ms=[](int ms)
    {
        QEventLoop loop;
        QTimer::singleShot(ms,&loop,&QEventLoop::quit);
        loop.exec();
    };
    const QString dir=tmp+"/two_windows";
    QDir().mkpath(dir);
    const QString prog=dir+"/gnss_receiver";
    write_file(prog,"#!/bin/sh\nsleep 20\n");
    QFile::setPermissions(prog,QFileDevice::ReadOwner|QFileDevice::WriteOwner|QFileDevice::ExeOwner);
    const QProcessEnvironment env=QProcessEnvironment::systemEnvironment();
    QSettings().remove("two_run");
    //(the second window opened first, then the first starts its receiver)
    ReceiverProcess second("gnss_receiver","two_run","two_receiver_b");
    ReceiverProcess first("gnss_receiver","two_run","two_receiver_a");
    QString err;
    CHECK(first.start(prog,{},env,err));
    wait_ms(300);
    CHECK(first.running()&&!first.other_running());
    qint64 pid=0;
    CHECK(second.other_running(&pid)&&(pid==first.pid()));
    CHECK(!second.running());
    CHECK(!second.start(prog,{},env,err));
    CHECK(err.contains("another JGNSS window started gnss_receiver")&&err.contains(QString::number(first.pid())));
    CHECK(QSettings().value("two_run/pid").toLongLong()==first.pid());
    //(the first's ends: its number goes, and the second can start)
    first.kill_tree();
    for(int i=0;(i<40)&&first.running();i++)wait_ms(100);
    wait_ms(1300);
    CHECK(!first.running()&&!second.other_running());
    CHECK(!QSettings().contains("two_run/pid"));
    CHECK(second.start(prog,{},env,err));
    wait_ms(300);
    CHECK(second.running()&&first.other_running());
    //(a window whose own run ends leaves another's number be: the first
    //starts nothing; the second's number is there; a third program's ends)
    {
        ReceiverProcess third("gnss_receiver","two_run_other","two_receiver_c");
        CHECK(third.start(prog,{},env,err));
        wait_ms(300);
        //(as if another window had started one since: the settings say the
        //second's)
        QSettings().setValue("two_run_other/pid",second.pid());
        third.kill_tree();
        for(int i=0;(i<40)&&third.running();i++)wait_ms(100);
        wait_ms(1300);
        CHECK(QSettings().value("two_run_other/pid").toLongLong()==second.pid());
        QSettings().remove("two_run_other");
    }
    second.kill_tree();
    for(int i=0;(i<40)&&second.running();i++)wait_ms(100);
    std::printf("two JGNSS windows: the second won't start a receiver beside the first's, and says so: \"%s\"\n",qPrintable(err.isEmpty()?QString("-"):err));
#endif
}

int main(int argc,char *argv[])
{
    //(the GUI's folders and settings in a folder of the test's own, never
    //the user's: results, points, settings and logs)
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
    QCoreApplication::setApplicationName("gnss_gui_series_tests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
    //(the times in UTC alone, the default, as these tests' words have them;
    //local time in brackets where a test says so)
    TimeShown::set_local_too(false);
    test_ordering();
    test_mean_and_rejection();
    test_provisional();
    test_datums(small_model(dir.path()));
    test_plot();
    test_rerun_rules();
    test_deleted_rule();
#ifdef Q_OS_UNIX
    test_tab();
    //(GNSS_TEST_ONLY=NAME[,NAME...]: the tests above and these alone, so the
    //rest can run side by side. test_tab puts the stand-in gnss_ppp on the PATH)
    const QStringList only=qEnvironmentVariable("GNSS_TEST_ONLY").split(',',Qt::SkipEmptyParts);
    int ran=0;
    auto run=[&](const char *name,const std::function<void()> &test)
    {
        if(!only.isEmpty()&&!only.contains(QString(name)))return;
        test();
        ran++;
    };
    const QString model=small_model(dir.path());
    run("tab_datum",[&]{test_tab_datum(model);});
    run("results_list",[]{test_results_list();});
    run("delete_days",[]{test_delete_days();});
    run("delete_results",[]{test_delete_results();});
    run("skip_unchanged",[]{test_skip_unchanged();});
    run("series_links",[]{test_series_links();});
    run("no_recreate",[]{test_no_recreate();});
    run("partly_out",[]{test_partly_out();});
    run("compact_panel",[&]{test_compact_panel(model);});
    run("small_screen",[&]{test_small_screen(model);});
    run("run_box",[&]{test_run_box(model);});
    run("result_tidy",[&]{test_result_tidy(model);});
    run("heading_and_days",[]{test_heading_and_days();});
    run("two_windows",[]{test_two_windows();});
    //(a name that isn't one mustn't pass for a test that ran)
    if(!only.isEmpty()&&(ran!=only.size()))
    {
        std::fprintf(stderr,"GNSS_TEST_ONLY: %d of its %d tests found\n",ran,(int)only.size());
        return 1;
    }
#endif
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_series_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_series_tests: all passed\n");
    return 0;
}
