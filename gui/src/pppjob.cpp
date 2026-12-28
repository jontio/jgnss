#include "pppjob.h"
#include "geodesy.h"
#include "timeshown.h"
//(gnss_ppp's sources list itself, compiled into the GUI: see CMakeLists)
#include "../../src/gnss/sources.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QProcess>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSettings>
#include <QStandardPaths>
#include <QTimeZone>

#include <algorithm>
#include <cmath>

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace pppjob {

QString default_station_dir()
{
    return QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath("gnss_rinex");
}

QString default_cache_dir()
{
    return QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath("gnss_products");
}

QString results_dir(const QString &cache)
{
    return QDir(cache).filePath("results");
}

QString cache_antex(const QString &cache)
{
    return cache.isEmpty()?QString():QDir(cache).filePath("antex/igs20.atx");
}

QString cache_gpt3(const QString &cache)
{
    return cache.isEmpty()?QString():QDir(cache).filePath("gpt3/gpt3_1.grd");
}

QString receiver_path(const QString &name)
{
    if(name.isEmpty())return QString();
    //(the receiver opens the name as it's given, in the folder it was
    //started in: ReceiverProcess::start's, the home folder. isRelativePath,
    //not !isAbsolute: Windows' "\x" is on the current drive, not relative)
    const QString p=QDir::isRelativePath(name)?QDir(QDir::homePath()).filePath(name):name;
    return QDir::toNativeSeparators(QDir::cleanPath(p));
}

QString receiver_daily_dir(const QString &obs_daily)
{
    //(as ReceiverSettings::args gives --obs-daily: trimmed, else the default)
    const QString t=obs_daily.trimmed();
    return receiver_path(t.isEmpty()?default_station_dir():t);
}

bool same_dir(const QString &a,const QString &b)
{
    const QString x=QDir::cleanPath(QDir::fromNativeSeparators(absolute_dir(a)));
    const QString y=QDir::cleanPath(QDir::fromNativeSeparators(absolute_dir(b)));
    if(x.isEmpty()||y.isEmpty())return false;
#ifdef Q_OS_WIN
    return x.compare(y,Qt::CaseInsensitive)==0;
#else
    return x==y;
#endif
}

QVector<DayFile> day_files(const QString &folder)
{
    QVector<DayFile> v;
    //(no folder: nothing, not the one the GUI was started in)
    if(folder.isEmpty())return v;
    const QFileInfoList fs=QDir(folder).entryInfoList(QDir::Files|QDir::Readable,QDir::NoSort);
    for(const QFileInfo &f:fs)
    {
        const QString l=f.fileName().toLower();
        //(the daily files: RINEX 3's .rnx, gzipped or not)
        if(!l.endsWith(".rnx")&&!l.endsWith(".rnx.gz"))continue;
        DayFile d;
        d.name=f.fileName();
        d.bytes=f.size();
        d.modified=f.lastModified();
        v.push_back(d);
    }
    //(the newest first; the same time in the name's order)
    std::sort(v.begin(),v.end(),[](const DayFile &a,const DayFile &b)
    {
        if(a.modified!=b.modified)return a.modified>b.modified;
        return a.name<b.name;
    });
    return v;
}

bool day_of(const QString &file_name,QDate &day)
{
    QString name=file_name;
    if(name.endsWith(".gz",Qt::CaseInsensitive))name.chop(3);
    //(an IGS long name: SSSSMRCCC_R_YYYYDDD0000_01D_30S_MO.rnx)
    static const QRegularExpression igs("_R_(\\d{4})(\\d{3})",QRegularExpression::CaseInsensitiveOption);
    QRegularExpressionMatch m=igs.match(name);
    int year=0,doy=0;
    if(m.hasMatch())
    {
        year=m.captured(1).toInt();
        doy=m.captured(2).toInt();
    }
    else
    {
        //(a short name: ssssDDD0.YYo; the two-digit year 80-99 is 19xx)
        static const QRegularExpression shortname("^[A-Za-z0-9]{4}(\\d{3})0\\.(\\d{2})[oOdD]$",QRegularExpression::CaseInsensitiveOption);
        m=shortname.match(name);
        if(!m.hasMatch()||(name.size()<12))return false;
        doy=m.captured(1).toInt();
        const int yy=m.captured(2).toInt();
        year=(yy>=80)?(1900+yy):(2000+yy);
    }
    if((year<1980)||(year>2100)||(doy<1)||(doy>366))return false;
    const QDate d=QDate(year,1,1).addDays(doy-1);
    //(a day 366 of a year that hasn't one: the 1st of January, a year on)
    if((d.year()!=year)||!d.isValid())return false;
    day=d;
    return true;
}

int interval_seconds(const QString &file_name)
{
    //(an IGS long name's interval: _30S_, _01S_, _15M_)
    static const QRegularExpression re("_(\\d{2})([SM])_",QRegularExpression::CaseInsensitiveOption);
    const QRegularExpressionMatch m=re.match(file_name);
    if(!m.hasMatch())return -1;
    const int n=m.captured(1).toInt();
    if(n<=0)return -1;
    return (m.captured(2)=="M")?(60*n):n;
}

double hours_used(qint64 epochs,int interval_s)
{
    if((epochs<=0)||(interval_s<=0))return -1;
    return epochs*(double)interval_s/3600.0;
}

int count_epochs(const QString &file)
{
    if(file.endsWith(".gz",Qt::CaseInsensitive))return -1;
    QFile f(file);
    if(!f.open(QIODevice::ReadOnly))return -1;
    int n=0;
    while(!f.atEnd())
    {
        const QByteArray line=f.readLine();
        if(!line.isEmpty()&&line.at(0)=='>')n++;
    }
    //(an empty or unreadable file: unknown rather than none)
    return (n>0)?n:-1;
}

QStringList fetch_args(const QDate &day,const QString &cache,const QString &set)
{
    return QStringList{"fetch","--from",day.toString("yyyy-MM-dd"),"--days","1",
                       "--set",set,"--cache",cache};
}

QStringList run_args(const QString &obs,const QString &cache,const QString &out,
                     const QString &set,bool l5,bool bds,
                     const QString &sources,bool cache_only,
                     const QString &antenna,double arp_height,double mask,
                     bool keep_superseded,bool ar,double predicted_hours,bool force)
{
    QStringList a{"run","--obs",obs,"--cache",cache,"--set",set,"--progress"};
    if(force)a<<"--force";
    if(!sources.isEmpty())a<<"--sources"<<sources;
    if(cache_only)a<<"--cache-only";
    if(keep_superseded)a<<"--keep-superseded";
    if(l5)a<<"--l5";
    if(bds)a<<"--bds";
    //(gnss_ppp fixes when the products allow it by default: Off is said)
    if(ar)a<<"--ar";
    else a<<"--ar"<<"off";
    if(!antenna.trimmed().isEmpty())a<<"--antenna"<<antenna.trimmed();
    if(std::isfinite(arp_height))a<<"--arp-height"<<QString::number(arp_height,'g',12);
    if(mask!=10.0)a<<"--mask"<<QString::number(mask,'g',12);
    if(std::isfinite(predicted_hours)&&(std::fabs(predicted_hours-gnss::ppp_nrt_predicted_hours_default)>1e-9))
        a<<"--predicted-hours"<<QString::number(predicted_hours,'g',12);
    a<<"--out"<<out;
    return a;
}

QStringList check_args(const QString &obs,const QString &cache,const QString &set,
                       const QString &sources,bool cache_only)
{
    QStringList a{"check","--obs",obs,"--cache",cache,"--set",set};
    if(!sources.isEmpty())a<<"--sources"<<sources;
    if(cache_only)a<<"--cache-only";
    return a;
}

QString find_program(const QString &name)
{
    auto ok=[](const QString &p){const QFileInfo f(p);return f.isFile()&&f.isExecutable();};
    const QString app=QCoreApplication::applicationDirPath();
    //(beside the GUI first: the unzipped package's gnss_ppp.exe; then on the
    //PATH; then the build next to gui/build)
    for(const QString &p:{QStandardPaths::findExecutable(name,{app}),
                          QStandardPaths::findExecutable(name),
                          QDir::cleanPath(app+"/../../src/build/"+name),
                          QDir::homePath()+"/git/gps/src/build/"+name})
        if(!p.isEmpty()&&ok(p))return p;
    return QString();
}

QString absolute_dir(const QString &path)
{
    QString t=path.trimmed();
    if(t.isEmpty())return QString();
    if((t=="~")||t.startsWith("~/"))t=QDir::homePath()+t.mid(1);
    return QDir(t).absolutePath();
}

//(an empty or unusable stored height: the RINEX header's)
static double stored_height(const QVariant &v)
{
    if(!v.isValid()||v.isNull())return qQNaN();
    if(v.userType()==QMetaType::Double)
    {
        const double d=v.toDouble();
        return std::isfinite(d)?d:qQNaN();
    }
    const QString t=v.toString().trimmed();
    if(t.isEmpty())return qQNaN();
    bool ok=false;
    const double d=t.toDouble(&ok);
    return ok?d:qQNaN();
}

Settings load_settings(QSettings &st)
{
    Settings s;
    //(the station: the folder the receiver saves its daily files into, or
    //one of its own. From before the tick, an empty folder or the
    //receiver's is the receiver's, any other its own: the same folder)
    const QString receiver=receiver_daily_dir(st.value("run/obs_daily").toString());
    const QString stored=st.value("ppp/station_dir").toString();
    if(st.contains("ppp/station_same"))s.station_same=st.value("ppp/station_same").toBool();
    else s.station_same=stored.trimmed().isEmpty()||same_dir(stored,receiver);
    //(the stored text when it names the folder: as it was written)
    if(s.station_same)s.station_dir=same_dir(stored,receiver)?stored:receiver;
    else s.station_dir=stored.trimmed().isEmpty()?receiver:stored;
    s.cache_dir=st.value("ppp/cache_dir",default_cache_dir()).toString();
    s.set=st.value("ppp/set","auto").toString();
    s.cache_only=st.value("ppp/cache_only",false).toBool();
    s.signals_mode=st.value("ppp/signals","auto").toString();
    //(before the signals choice there was the LC29H switch: off was GPS only)
    if(!st.contains("ppp/signals")&&st.contains("ppp/l5_bds")&&!st.value("ppp/l5_bds").toBool())
        s.signals_mode="gps";
    s.antenna=st.value("ppp/antenna","").toString();
    s.arp_height=stored_height(st.value("ppp/arp_height"));
    s.mask=st.value("ppp/mask",10.0).toDouble();
    if(!std::isfinite(s.mask))s.mask=10.0;
    s.keep_superseded=st.value("ppp/keep_superseded",false).toBool();
    s.auto_upgrade=st.value("ppp/auto_upgrade",true).toBool();
    //(ambiguity resolution: on, "when the products allow it", unless Off
    //was the user's own choice. Off is only ever saved as one (ppp/ar_chosen);
    //an "off" without it is the old default written back unchosen, and takes
    //the new default)
    s.ar="auto";
    if(st.value("ppp/ar_chosen",false).toBool()&&(st.value("ppp/ar").toString()=="off"))s.ar="off";
    s.auto_process=st.value("ppp/auto_process",false).toBool();
    //(a near-real-time run's predicted part: the default unless chosen)
    {
        bool ok=false;
        const double h=st.value("ppp/predicted_hours").toDouble(&ok);
        if(st.contains("ppp/predicted_hours")&&ok&&std::isfinite(h)&&(h>=0)&&(h<=24))s.predicted_hours=h;
    }
    return s;
}

void save_settings(QSettings &st,const Settings &s)
{
    st.setValue("ppp/station_dir",s.station_dir);
    st.setValue("ppp/station_same",s.station_same);
    st.setValue("ppp/cache_dir",s.cache_dir);
    st.setValue("ppp/set",s.set);
    st.setValue("ppp/cache_only",s.cache_only);
    st.setValue("ppp/signals",s.signals_mode);
    st.setValue("ppp/antenna",s.antenna);
    st.setValue("ppp/arp_height",
                std::isfinite(s.arp_height)?QVariant(s.arp_height):QVariant(QString()));
    st.setValue("ppp/mask",s.mask);
    st.setValue("ppp/keep_superseded",s.keep_superseded);
    st.setValue("ppp/auto_upgrade",s.auto_upgrade);
    st.setValue("ppp/ar",s.ar);
    //(Off differs from the default, so it is a choice the default never
    //overrides; "auto" follows the default)
    st.setValue("ppp/ar_chosen",s.ar!="auto");
    st.setValue("ppp/auto_process",s.auto_process);
    //(stored only when chosen: the default (ppp_limits.h) may change, and
    //then reaches everyone who left it)
    if(std::fabs(s.predicted_hours-gnss::ppp_nrt_predicted_hours_default)>1e-9)
        st.setValue("ppp/predicted_hours",s.predicted_hours);
    else st.remove("ppp/predicted_hours");
    //(the old LC29H switch: the signals choice replaces it)
    st.remove("ppp/l5_bds");
}

void choose_station(QSettings &st,Settings &s,const QString &folder)
{
    const QString receiver=receiver_daily_dir(st.value("run/obs_daily").toString());
    s.station_same=folder.trimmed().isEmpty()||same_dir(folder,receiver);
    s.station_dir=folder.trimmed().isEmpty()?receiver:folder;
    st.setValue("ppp/station_dir",s.station_dir);
    st.setValue("ppp/station_same",s.station_same);
}

static QString signals_label(const QString &mode)
{
    if(mode=="lc29h")return "LC29H set (L5 + BeiDou)";
    if(mode=="gps")return "GPS only";
    return "from the file";
}

QString settings_summary(const Settings &s)
{
    QString t=QString("Products: %1 · signals: %2").arg(set_plain_name(s.set),signals_label(s.signals_mode));
    if(s.cache_only)t+=" · cache only (no downloads)";
    //(fixing is the default, said only when it's off)
    if(s.ar=="off")t+=" · ambiguities not fixed (float only)";
    if(s.auto_process)t+=" · each day processed once it's over";
    return t;
}

QString cache_line(const Settings &s)
{
    const QString cache=absolute_dir(s.cache_dir);
    return "Products kept in "+(cache.isEmpty()?QString("(no folder chosen)"):QDir::toNativeSeparators(cache));
}

SignalFlags signals_for(const QString &obs_file,const QString &mode)
{
    if(mode=="gps")return {false,false};
    if(mode=="lc29h")return {true,true};
    //(automatic: the day's RINEX 3 header. Until a code is seen, a header
    //that can't be read falls back to both flags, the old behaviour)
    SignalFlags f;
    f.l5=false;
    f.bds=false;
    if(obs_file.endsWith(".gz",Qt::CaseInsensitive))return {true,true};
    QFile file(obs_file);
    if(!file.open(QIODevice::ReadOnly))return {true,true};
    bool in_obs=false,any=false;
    int lines=0;
    while(!file.atEnd()&&(lines++<5000))
    {
        QByteArray raw=file.readLine();
        if(raw.endsWith('\n'))raw.chop(1);
        if(raw.endsWith('\r'))raw.chop(1);
        const QString line=QString::fromUtf8(raw);
        if(line.contains("END OF HEADER"))break;
        //(header labels are in the last 20 columns; an OBS TYPES block's
        //continuation line has blanks there)
        const QString label=(line.size()>60)?line.mid(60).trimmed():QString();
        if(!label.isEmpty())in_obs=(label=="SYS / # / OBS TYPES");
        if(!in_obs)continue;
        //(the codes as "G 16 C1C L1C C5Q ..."; the system and count aren't)
        const QStringList tok=line.left(60).split(QRegularExpression("\\s+"),Qt::SkipEmptyParts);
        for(const QString &t:tok)
        {
            if((t.size()!=3)||!t.at(0).isLetter()||!t.at(1).isDigit())continue;
            any=true;
            if(t.at(1)=='5')f.l5=true;          //(L5/E5a/B2a)
            if((t=="C2I")||(t=="C5P"))f.bds=true; //(BeiDou's B1I and B2a)
        }
    }
    if(!any)return {true,true};
    return f;
}

static double number(const QJsonValue &v,double missing=qQNaN())
{
    return v.isDouble()?v.toDouble():missing;
}

bool parse_result(const QByteArray &json,Result &r,QString &error)
{
    QJsonParseError pe;
    const QJsonDocument doc=QJsonDocument::fromJson(json,&pe);
    if(pe.error!=QJsonParseError::NoError)
    {
        error="not JSON: "+pe.errorString();
        return false;
    }
    if(!doc.isObject())
    {
        error="not a JSON object";
        return false;
    }
    const QJsonObject o=doc.object();
    const QJsonObject sol=o.value("solution").toObject();
    const QJsonArray xyz=sol.value("xyz").toArray(),sig=sol.value("sigma_enu").toArray();
    if((xyz.size()!=3)||(sig.size()!=3))
    {
        error="no solution.xyz and solution.sigma_enu (three each)";
        return false;
    }
    for(int i=0;i<3;i++)
    {
        r.xyz[i]=number(xyz[i]);
        r.sigma_enu[i]=number(sig[i]);
        if(!std::isfinite(r.xyz[i])||!std::isfinite(r.sigma_enu[i]))
        {
            error="solution.xyz or solution.sigma_enu has a value that isn't a number";
            return false;
        }
    }
    r.sigma_kind=sol.value("sigma_kind").toString();
    r.sigma_block_minutes=number(sol.value("sigma_block_minutes"));
    r.sigma_blocks=sol.value("sigma_blocks").isDouble()?sol.value("sigma_blocks").toInt():-1;
    r.sigma_blocks_needed=sol.value("sigma_blocks_needed").isDouble()?sol.value("sigma_blocks_needed").toInt():-1;
    {
        const QJsonArray k=sol.value("sigma_k_enu").toArray();
        if(k.size()==3)for(int i=0;i<3;i++)r.sigma_k_enu[i]=number(k[i]);
    }
    r.sigma_scale=number(sol.value("sigma_scale"));
    r.date=QDate::fromString(sol.value("date").toString(),Qt::ISODate);
    r.station=sol.value("station").toString();
    r.n_epochs=(qint64)sol.value("n_epochs").toDouble();
    r.n_arcs=(qint64)sol.value("n_arcs").toDouble();
    r.n_arcs_used=(qint64)sol.value("n_arcs_used").toDouble();
    r.n_rejected=(qint64)sol.value("n_rejected").toDouble();
    r.sigma0=number(sol.value("sigma0"));
    r.iterations=sol.value("iterations").toInt();
    const QJsonObject ex=o.value("extra").toObject();
    r.set=ex.value("set").toString();
    if(r.set.isEmpty())r.set=o.value("set").toString();
    r.frame=ex.value("frame").toString();
    r.sp3=ex.value("sp3").toString();
    r.clk=ex.value("clk").toString();
    r.erp=ex.value("erp").toString();
    r.antex=ex.value("antex").toString();
    r.gpt3=ex.value("gpt3").toString();
    r.isb_galileo=number(ex.value("isb_galileo"));
    r.isb_beidou=number(ex.value("isb_beidou"));
    //(the code biases' file, and whether the ERP's and BIA's were said at
    //all: an empty one said is one the run went without)
    r.bia=ex.value("bia").toString();
    r.bia_said=ex.contains("bia");
    r.erp_said=ex.contains("erp");
    for(const QJsonValue &v:ex.value("degraded").toArray())
        if(v.isString()&&!v.toString().trimmed().isEmpty())r.degraded<<v.toString().trimmed();
    //(the data's first and last epochs, "2026-12-06T18:41:00", when the run
    //says them; read as UTC, never through local time, where one in the
    //hour daylight saving skips was moved or lost)
    for(const char *key:{"first_epoch","last_epoch"})
    {
        const QDateTime t=TimeShown::from_utc_iso(ex.value(key).toString());
        if(!t.isValid())continue;
        if(QByteArray(key)=="first_epoch")r.first_epoch=t;
        else r.last_epoch=t;
    }
    //(a near-real-time run's account and the run's own provisional reasons)
    {
        const QJsonObject nrt=ex.value("nrt").toObject();
        auto utc=[](const QJsonValue &v){return TimeShown::from_utc_iso(v.toString());};
        r.nrt_observed_until=utc(nrt.value("observed_until"));
        r.data_last_epoch=utc(nrt.value("data_last_epoch"));
        if(nrt.value("hours_left_out").isDouble())r.nrt_hours_left_out=nrt.value("hours_left_out").toDouble();
        if(nrt.value("hours_predicted").isDouble())r.nrt_hours_predicted=nrt.value("hours_predicted").toDouble();
        //(the window on its predicted part, from 8 Dec 2026: null with
        //--allow-predicted's no limit; absent from older runs)
        if(nrt.value("predicted_window_hours").isDouble())r.nrt_window_hours=nrt.value("predicted_window_hours").toDouble();
        else if(nrt.contains("predicted_window_hours")&&nrt.value("predicted_window_hours").isNull())r.nrt_window_hours=-1;
        if(nrt.value("predicted_past_end_hours").isDouble())r.nrt_past_end_hours=nrt.value("predicted_past_end_hours").toDouble();
        r.nrt_less_sure=nrt.value("less_sure").toBool();
        r.nrt_more_than_half=nrt.value("more_than_half_left_out").toBool();
        for(const QJsonValue &v:ex.value("provisional").toArray())
            if(v.isString()&&!v.toString().trimmed().isEmpty())r.provisional_notes<<v.toString().trimmed();
    }
    //(the formal sigmas, when the run wrote them; the sigmas' scale is read above)
    {
        const QJsonArray f=sol.value("sigma_formal_enu").toArray();
        if(f.size()==3)for(int i=0;i<3;i++)r.sigma_formal_enu[i]=number(f[i]);
    }
    //(each system's satellites and observations, if the run counts them:
    //extra.system as {"G": {"satellites": 9, "observations": 7610}, ...},
    //{"G": 9, ...} or {"G": {"n": 9}, ...}; extra.systems too. A run that
    //only names its systems has extra.systems as an array)
    QJsonObject sys=ex.value("system").toObject();
    if(sys.isEmpty())sys=ex.value("systems").toObject();
    for(auto it=sys.constBegin();it!=sys.constEnd();++it)
    {
        int n=-1;
        qint64 obs=-1;
        if(it.value().isDouble())n=it.value().toInt();
        else if(it.value().isObject())
        {
            const QJsonObject so=it.value().toObject();
            if(so.value("satellites").isDouble())n=so.value("satellites").toInt();
            else if(so.value("n").isDouble())n=so.value("n").toInt();
            else if(so.value("count").isDouble())n=so.value("count").toInt();
            else if(so.value("used").isDouble())n=so.value("used").toInt();
            if(so.value("observations").isDouble())obs=(qint64)so.value("observations").toDouble();
        }
        if(n>=0)
        {
            r.systems.insert(it.key(),n);
            r.have_systems=true;
        }
        if(obs>=0)r.system_observations.insert(it.key(),obs);
    }
    const QJsonArray names=ex.value("systems").toArray();
    for(const QJsonValue &v:names)if(v.isString())r.systems_present<<v.toString();
    //(ambiguity resolution, when the run had --ar)
    const QJsonObject ar=o.value("ar").toObject();
    if(!ar.isEmpty())
    {
        r.ar_state=ar.value("state").toString();
        r.ar_why=ar.value("why").toString();
        r.ar_wide_lanes=ar.value("wide_lanes").toInt();
        r.ar_eligible=ar.value("eligible").toInt();
        r.ar_narrow_lanes=ar.value("narrow_lanes").toInt();
        r.ar_single_differences=ar.value("single_differences").toInt();
        r.ar_ratio=number(ar.value("ratio"));
        r.ar_success=number(ar.value("success"));
    }
    //(New Zealand's datums, when the run wrote them: the epoch always, the
    //NZGD2000 position and NZVD2016 height in New Zealand, else why not)
    const QJsonObject dt=o.value("datums").toObject();
    if(!dt.isEmpty())
    {
        r.have_datums=true;
        const QDateTime e=QDateTime::fromString(dt.value("epoch").toString(),Qt::ISODate);
        if(e.isValid())r.epoch=e.toUTC();
        r.epoch_year=number(dt.value("epoch_year"));
        const QJsonObject nz=dt.value("nzgd2000").toObject();
        const double la=number(nz.value("lat")),lo=number(nz.value("lon")),hh=number(nz.value("h"));
        if(std::isfinite(la)&&std::isfinite(lo)&&std::isfinite(hh))
        {
            r.have_nzgd2000=true;
            r.nz_lat=la;
            r.nz_lon=lo;
            r.nz_h=hh;
        }
        const QJsonObject vd=dt.value("nzvd2016").toObject();
        r.nzvd2016=number(vd.value("height"));
        r.geoid_height=number(vd.value("geoid_height"));
        const QJsonObject mo=dt.value("model").toObject();
        r.model_version=mo.value("version").toString();
        r.model_name=mo.value("name").toString();
        r.model_release=mo.value("release_date").toString();
        const QJsonObject go=dt.value("geoid").toObject();
        r.geoid_name=go.value("name").toString();
        r.geoid_grid=go.value("grid").toString();
        r.datum_note=dt.value("note").toString();
    }
    return true;
}

QString ambiguities_text(const Result &r)
{
    if(r.ar_state.isEmpty())return QString();
    if(r.ar_state=="fixed")
    {
        QString t=QString("fixed: %1 of %2 narrow lanes, %3 of %4 wide lanes")
            .arg(r.ar_narrow_lanes).arg(r.ar_single_differences).arg(r.ar_wide_lanes).arg(r.ar_eligible);
        if(std::isfinite(r.ar_ratio))t+=QString(" (ratio %1)").arg(r.ar_ratio,0,'f',1);
        return t;
    }
    return "float"+(r.ar_why.isEmpty()?QString():": "+r.ar_why);
}

//(the blocks' length in words: "hour", "30-minute")
static QString block_words(const Result &r)
{
    const double m=(std::isfinite(r.sigma_block_minutes)&&(r.sigma_block_minutes>0))?r.sigma_block_minutes:60.0;
    return (m==60.0)?QString("hour"):QString("%1-minute").arg(m,0,'f',0);
}

QString sigma_tooltip(const Result &r)
{
    QString kind=r.sigma_kind;
    //(a result from before the kind was written: times k when its scale says so)
    if(kind.isEmpty())kind=(std::isfinite(r.sigma_scale)&&(r.sigma_scale>1.0))?"residual k":"formal";
    if(sigma_from_too_few(r))
        return QString("The session's own estimate of the 1 sigma from its residuals, but in %1 %2 block%3, too few "
                       "to tell (it needs %4 or more; inside one clock hour it comes out nought): it may be far too "
                       "small. gnss_ppp gives the larger of it and the formal one times the square root of the residual "
                       "autocorrelation time for so few blocks now: process the day again for it.")
            .arg(r.sigma_blocks).arg(block_words(r)).arg((r.sigma_blocks==1)?"":"s")
            .arg((r.sigma_blocks_needed>0)?r.sigma_blocks_needed:8);
    if(kind=="blocks")
    {
        const double m=(std::isfinite(r.sigma_block_minutes)&&(r.sigma_block_minutes>0))?r.sigma_block_minutes:60.0;
        return QString("This day's own estimate of the 1 sigma: how much the day's own residuals, taken in "
                       "%1-minute blocks%2, move the position. Errors that last minutes, and errors all the "
                       "satellites share (the troposphere's, the antenna's), are in it.\n"
                       "The products' own errors from day to day are not: one day's data can't see them, so "
                       "repeated days of the same place can scatter more than this.")
            .arg(m,0,'f',0).arg((r.sigma_blocks>0)?QString(" (%1 of them)").arg(r.sigma_blocks):QString());
    }
    if(kind=="larger")
        return QString("The larger, in each of east, north and up, of the session's own estimate from its residuals "
                       "in %1 %2 block%3 and the formal 1 sigma times the square root of its residual autocorrelation "
                       "time%4. The own estimate needs %5 blocks or more to be trusted alone: with fewer it can come "
                       "out far too small (inside one clock hour, nought); the formal one times its root leaves out the "
                       "errors the satellites share, so it is too small too, and the larger of the two is kept. The "
                       "products' own errors from day to day are in neither: a short session is worth less than a day.")
            .arg((r.sigma_blocks>=0)?QString::number(r.sigma_blocks):QString("too few")).arg(block_words(r))
            .arg((r.sigma_blocks==1)?"":"s")
            .arg(std::isfinite(r.sigma_scale)?QString(" (k %1)").arg(r.sigma_scale,0,'f',1):QString())
            .arg((r.sigma_blocks_needed>0)?r.sigma_blocks_needed:8);
    if(kind=="residual k")
        return QString("The formal 1 sigma times the square root of the day's residual autocorrelation time%1%2. "
                       "It leaves out the errors the satellites share and the products' day-to-day errors, so it is "
                       "optimistic.%3")
            .arg(std::isfinite(r.sigma_scale)?QString(" (k %1)").arg(r.sigma_scale,0,'f',1):QString())
            .arg(r.sigma_kind.isEmpty()?QString(": a result from before 8 December 2026"):QString(", as the run was asked"))
            .arg(r.sigma_kind.isEmpty()?QString(" Process the day again for the day's own estimate."):QString());
    return QString("The formal 1 sigma, from the observations' weights alone. It takes the 30-second epochs as "
                   "independent, which they aren't, so it is far too small.");
}

QString sigma_note(const Result &r)
{
    QString kind=r.sigma_kind;
    if(sigma_from_too_few(r))
        return QString("%1 %2 block%3, too few: may be far too small").arg(r.sigma_blocks).arg(block_words(r))
            .arg((r.sigma_blocks==1)?"":"s");
    if(kind=="blocks")
        return (r.sigma_blocks>0)?QString("%1 %2 blocks").arg(r.sigma_blocks).arg(block_words(r))
                                 :QString("%1 blocks").arg(block_words(r));
    if(kind=="larger")
        return QString("%1 %2 block%3, too few alone: the larger of it and the formal one times √k")
            .arg((r.sigma_blocks>=0)?QString::number(r.sigma_blocks):QString("too few")).arg(block_words(r))
            .arg((r.sigma_blocks==1)?"":"s");
    if(kind.isEmpty())
        return (std::isfinite(r.sigma_scale)&&(r.sigma_scale>1.0))?QString("the formal one times √k, from before 8 Dec 2026")
                                                                 :QString("formal");
    if(kind=="residual k")return "the formal one times √k";
    return "formal";
}

void weight_sigma(const Result &r,double out[3])
{
    for(int i=0;i<3;i++)
    {
        out[i]=r.sigma_enu[i];
        if(std::isfinite(r.sigma_k_enu[i])&&!(out[i]>=r.sigma_k_enu[i]))out[i]=r.sigma_k_enu[i];
    }
}

bool sigma_outdated(const Result &r)
{
    return r.sigma_kind.trimmed().isEmpty()||sigma_from_too_few(r);
}

bool sigma_from_too_few(const Result &r)
{
    //(the builds of 8 Dec morning (ppp-sigma) used the block sigma with any
    //number of blocks and didn't write how many were needed: gnss_ppp's 8)
    const int need=(r.sigma_blocks_needed>0)?r.sigma_blocks_needed:8;
    return (r.sigma_kind=="blocks")&&(r.sigma_blocks>=0)&&(r.sigma_blocks<need);
}

QDateTime result_epoch(const Result &r)
{
    if(r.epoch.isValid())return r.epoch;
    if(r.date.isValid())return QDateTime(r.date,QTime(12,0),QTimeZone::utc());
    return QDateTime();
}

double decimal_year(const QDateTime &utc)
{
    if(!utc.isValid())return qQNaN();
    const QDateTime t=utc.toUTC();
    const int y=t.date().year();
    const QDateTime a(QDate(y,1,1),QTime(0,0),QTimeZone::utc()),b(QDate(y+1,1,1),QTime(0,0),QTimeZone::utc());
    return y+(double)a.msecsTo(t)/(double)a.msecsTo(b);
}

QString result_file(const QString &results_dir,const QDate &day)
{
    if(results_dir.isEmpty()||!day.isValid())return QString();
    return QDir(results_dir).filePath(QString("RESULT_%1%2.json")
        .arg(day.year()).arg(day.dayOfYear(),3,10,QChar('0')));
}

//(a superseded result's IGS-like name: RESULT_YYYYDDD_<set-tag>_<run-stamp>
//(the run-stamp YYYYDDDhhmm); its day, set tag and run-stamp)
static bool archived_name(const QString &file_name,QDate &day,QString &set,qint64 &run_stamp)
{
    static const QRegularExpression re("^RESULT_(\\d{4})(\\d{3})_([A-Za-z0-9][A-Za-z0-9-]*)_(\\d{4})(\\d{3})(\\d{4})\\.json$",
                                       QRegularExpression::CaseInsensitiveOption);
    //(one whose file didn't say its set and run: RESULT_YYYYDDD_older_N.json)
    static const QRegularExpression older("^RESULT_(\\d{4})(\\d{3})_older_(\\d+)\\.json$",
                                          QRegularExpression::CaseInsensitiveOption);
    const QRegularExpressionMatch o=older.match(QFileInfo(file_name).fileName());
    if(o.hasMatch())
    {
        const int year=o.captured(1).toInt();
        const QDate d=QDate(year,1,1).addDays(o.captured(2).toInt()-1);
        if(!d.isValid()||(d.year()!=year))return false;
        day=d;
        set.clear();
        run_stamp=0;
        return true;
    }
    const QRegularExpressionMatch m=re.match(QFileInfo(file_name).fileName());
    if(!m.hasMatch())return false;
    const int year=m.captured(1).toInt();
    const int doy=m.captured(2).toInt();
    const QDate d=QDate(year,1,1).addDays(doy-1);
    if(!d.isValid()||(d.year()!=year))return false;
    day=d;
    set=m.captured(3);
    run_stamp=(m.captured(4)+m.captured(5)+m.captured(6)).toLongLong();
    return true;
}

QStringList archived_results(const QString &results_dir,const QDate &day)
{
    QStringList out;
    if(results_dir.isEmpty()||!day.isValid())return out;
    const QString prefix=QString("RESULT_%1%2_").arg(day.year()).arg(day.dayOfYear(),3,10,QChar('0'));
    const QFileInfoList fs=QDir(results_dir).entryInfoList({prefix+"*.json"},
                                                          QDir::Files|QDir::Readable,QDir::NoSort);
    QVector<QPair<qint64,QString>> hits;
    for(const QFileInfo &f:fs)
    {
        QDate d;
        QString set;
        qint64 stamp=0;
        if(!archived_name(f.fileName(),d,set,stamp))continue;
        if(d!=day)continue;
        hits.push_back({stamp,f.absoluteFilePath()});
    }
    //(the newest run's first; the same run in the name's order)
    std::sort(hits.begin(),hits.end(),[](const QPair<qint64,QString> &a,const QPair<qint64,QString> &b)
    {
        if(a.first!=b.first)return a.first>b.first;
        return a.second<b.second;
    });
    for(const QPair<qint64,QString> &h:hits)out<<h.second;
    return out;
}

QString archived_result_set(const QString &file)
{
    QDate day;
    QString set;
    qint64 stamp=0;
    return archived_name(QFileInfo(file).fileName(),day,set,stamp)?set:QString();
}

QString archived_result_label(const QString &file)
{
    QDate day;
    QString set;
    qint64 stamp=0;
    if(!archived_name(QFileInfo(file).fileName(),day,set,stamp))return QFileInfo(file).fileName();
    //(an older result whose file didn't say its products)
    if(set.isEmpty())return "an earlier result (its products not recorded)";
    return product_label(set,QFileInfo(file).fileName());
}

DayStatus day_status(const QString &results_dir,const QDate &day)
{
    DayStatus s;
    if(!day.isValid())return s;
    s.path=result_file(results_dir,day);
    if(s.path.isEmpty()||!QFileInfo::exists(s.path))return s;
    const QFileInfo fi(s.path);
    s.when=fi.lastModified();
    QFile f(s.path);
    if(!f.open(QIODevice::ReadOnly))
    {
        s.state=DayState::Failed;
        s.error="can't read it ("+f.errorString()+")";
        return s;
    }
    QString err;
    if(!parse_result(f.readAll(),s.result,err))
    {
        s.state=DayState::Failed;
        s.error=err;
        return s;
    }
    s.state=DayState::Processed;
    return s;
}

bool parse_step(const QString &line,Step &step)
{
    QString t=line.trimmed();
    if(!t.startsWith("@step "))return false;
    t=t.mid(6).trimmed();
    step=Step();
    const QStringList tok=t.split(QRegularExpression("\\s+"),Qt::SkipEmptyParts);
    for(const QString &kv:tok)
    {
        const int at=kv.indexOf('=');
        if(at<=0)continue;
        //(gnss_ppp %-encodes '%', blanks and line ends in a value: a path
        //with spaces is one word)
        const QString k=kv.left(at);
        const QString v=QString::fromUtf8(QByteArray::fromPercentEncoding(kv.mid(at+1).toUtf8()));
        if(k=="kind")step.kind=v;
        else if(k=="state")step.state=v;
        else if(k=="retry")step.retry=v.toInt();
        else if(k=="set")step.set=v;
        else if(k=="run")step.run=v;
        else if(k=="upgraded")step.upgraded=v;
        else if(k=="notout")step.notout=v;
        else if(k=="incomplete")
        {
            step.notout=v;
            step.incomplete=true;
        }
        else if(k=="due")step.due=v;
        else if(k=="unreachable")step.unreachable=v;
        else if(k=="missing")step.missing=v.split(',',Qt::SkipEmptyParts);
        else if(k=="epochs")step.epochs=v.toLongLong();
        else if(k=="sigma0")step.sigma0=v.toDouble();
        else if(k=="iterations")step.iterations=v.toInt();
        else if(k=="path")step.path=v;
        else if(k=="note")step.note=v;
        else if(k=="unchanged")step.unchanged=v.toInt();
        else if(k=="hash")step.hash=v;
        else if(k=="when")
        {
            //(UTC, "2026-12-08T21:04:33Z")
            QDateTime t=QDateTime::fromString(v,Qt::ISODate);
            if(t.isValid()&&(t.timeSpec()==Qt::LocalTime))t=QDateTime(t.date(),t.time(),QTimeZone::utc());
            step.when=t.isValid()?t.toUTC():QDateTime();
        }
    }
    if(step.kind.isEmpty()||step.state.isEmpty())return false;
    static const QStringList states={"begin","busy","cached","ok","missing"};
    return states.contains(step.state);
}

bool parse_check(const QString &line,CheckAnswer &answer)
{
    answer=CheckAnswer();
    QString t=line.trimmed();
    if(!t.startsWith("@check "))return false;
    t=t.mid(7).trimmed();
    QString state;
    const QStringList tok=t.split(QRegularExpression("\\s+"),Qt::SkipEmptyParts);
    for(const QString &kv:tok)
    {
        const int at=kv.indexOf('=');
        if(at<=0)continue;
        const QString k=kv.left(at),v=kv.mid(at+1);
        if(k=="set")answer.set=v;
        else if(k=="run")answer.run=v;
        else if(k=="state")state=v;
        else if(k=="partial")answer.partial=v;
        else if(k=="unreachable")answer.unreachable=v;
        else if(k=="missing")answer.missing=v.split(',',Qt::SkipEmptyParts);
        else if(k=="checked")answer.checked=TimeShown::from_utc_iso(v);
    }
    //(the contract's two shapes: a tier, or none. Anything else is ignored)
    if(state=="none")return true;
    if(state.isEmpty()&&!answer.set.isEmpty())
    {
        answer.available=true;
        return true;
    }
    return false;
}

QString set_plain_name(const QString &tag)
{
    if(tag=="auto")return "Auto (best available)";
    if(tag=="wum-nrt")return "Wuhan preliminary";
    if(tag=="wum-rap")return "Wuhan rapid";
    if(tag=="wum-fin")return "Wuhan final";
    if(tag=="gfz-rap")return "GFZ rapid";
    if(tag=="igs-fin")return "IGS final";
    if(tag=="igs-rap")return "IGS rapid";
    if(tag=="igs-ult")return "IGS preliminary";
    if(tag=="cod-fin")return "CODE final";
    if(tag=="esa-fin")return "ESA final";
    return tag.isEmpty()?QString("(not said)"):tag;
}

//(a set that publishes several runs a day, whose run's time is its name's:
//Wuhan's near-real-time and IGS's ultra-rapid. The daily sets' files are
//0000 and are not named as a run)
static bool run_based_set(const QString &tag)
{
    return (tag=="wum-nrt")||(tag=="igs-ult");
}

//(a product's IGS-style name: SSSS..._YYYYDDDhhmm_...; the day and hhmm)
static bool product_run_time(const QString &product_file,int &year,int &doy,int &hhmm)
{
    static const QRegularExpression re("_(\\d{4})(\\d{3})(\\d{4})(?:_|\\.)");
    const QRegularExpressionMatch m=re.match(QFileInfo(product_file).fileName());
    if(!m.hasMatch())return false;
    year=m.captured(1).toInt();
    doy=m.captured(2).toInt();
    hhmm=m.captured(3).toInt();
    const QDate day=QDate(year,1,1).addDays(doy-1);
    if(!day.isValid()||(day.year()!=year))return false;
    if((hhmm<0)||(hhmm>2359)||((hhmm%100)>=60))return false;
    return true;
}

QString product_run_phrase(const QString &product_file)
{
    int year=0,doy=0,hhmm=0;
    if(!product_run_time(product_file,year,doy,hhmm))return QString();
    const QDate day=QDate(year,1,1).addDays(doy-1);
    return QString("the %1 %2:%3 UTC run").arg(day.toString("d MMM"))
        .arg(hhmm/100,2,10,QChar('0')).arg(hhmm%100,2,10,QChar('0'));
}

QString product_label(const QString &set,const QString &product_file)
{
    const QString name=set_plain_name(set);
    int year=0,doy=0,hhmm=0;
    if(!product_run_time(product_file,year,doy,hhmm))return name;
    if((hhmm==0)&&!run_based_set(set))return name;
    return name+", "+product_run_phrase(product_file);
}

QString product_run_cover(const QString &set,const QString &product_file)
{
    if(!run_based_set(set))return QString();
    const QDateTime t=run_start(product_file);
    if(!t.isValid())return QString();
    return "observed until "+t.addSecs((qint64)nrt_observed_hours*3600).toString("d MMM HH:mm")+" UTC";
}

QString product_label_cover(const QString &set,const QString &product_file)
{
    const QString c=product_run_cover(set,product_file);
    return product_label(set,product_file)+(c.isEmpty()?QString():" ("+c+")");
}

QString product_run_tip(const QString &set,const QString &product_file,const QDate &day)
{
    if(!run_based_set(set))return QString();
    const QDateTime t=run_start(product_file);
    if(!t.isValid())return QString();
    const QDateTime until=t.addSecs((qint64)nrt_observed_hours*3600);
    //(its times on its GPS hour, as named, said so: "Product times are GPS
    //time, 18 s ahead of UTC: ...")
    QString note=product_time_note();
    note[0]=note[0].toUpper();
    QString s=QString("A preliminary run is named by when it starts: this one %1 UTC. Its orbits and clocks "
                      "are observed for the %2 hours from then, until %3 UTC, and predicted after.")
        .arg(t.toString("d MMM yyyy HH:mm")).arg(nrt_observed_hours).arg(until.toString("d MMM yyyy HH:mm"));
    if(day.isValid())
    {
        const QDateTime day0(day,QTime(0,0),QTimeZone::utc()),day1(day.addDays(1),QTime(0,0),QTimeZone::utc());
        if(until<=day0)
            s+=QString(" So it observes none of %1: data on it is all on its predicted part.").arg(day_short(day));
        else if(until>=day1)
            s+=QString(" So it observes all of %1.").arg(day_short(day));
        else
            s+=QString(" So for %1 it covers the data up to %2 UTC; data after that is left out (or run on the "
                       "predicted part: Settings, PPP), and the day is processed again when a later run is out.")
                .arg(day_short(day),until.toString("HH:mm"));
    }
    return s+" "+note;
}

QString day_name(const QDate &day)
{
    if(!day.isValid())return QString();
    return QString("%1 UTC (GPS day %2)").arg(day.toString("ddd d MMM yyyy")).arg(day.dayOfYear());
}

QString day_short(const QDate &day,bool year,bool weekday)
{
    if(!day.isValid())return QString();
    return day.toString(QString(weekday?"ddd ":"")+(year?"d MMM yyyy":"d MMM"))+" UTC";
}

QString day_tip()
{
    return "The days here are GPS days, as the daily files and the products are: midnight to midnight in GPS time, "
           "which runs 18 s ahead of UTC, so each is a UTC day within 18 s. \"GPS day 340\" is its day of the year, "
           "as the files are named. The data's times on this tab are UTC; "+product_time_note();
}

QDateTime data_utc(const QDateTime &gps_time)
{
    if(!gps_time.isValid())return QDateTime();
    return gps_time.toUTC().addSecs(-gps_leap_seconds);
}

QString data_span_tip(const QDateTime &first_gps,const QDateTime &last_gps)
{
    if(!first_gps.isValid()||!last_gps.isValid())return QString();
    return QString("The data's span is UTC, its epochs' GPS time less %1 leap seconds: its first epoch %2, its last "
                   "%3. Shown cut to the minute, both ends alike, so a whole GPS day reads 24 h.")
        .arg(gps_leap_seconds)
        .arg(TimeShown::utc_text(data_utc(first_gps),"d MMM yyyy HH:mm:ss"),
             TimeShown::utc_text(data_utc(last_gps),"d MMM yyyy HH:mm:ss"));
}

QString product_time_note()
{
    return QString("product times are GPS time, %1 s ahead of UTC: a run is named, and observed until, on its GPS "
                   "hour, so \"14:00 UTC\" there is 13:59:%2 UTC.").arg(gps_leap_seconds).arg(60-gps_leap_seconds);
}

Tier set_tier(const QString &set_tag)
{
    if((set_tag=="wum-fin")||(set_tag=="igs-fin")||(set_tag=="cod-fin")||(set_tag=="esa-fin"))
        return Tier::Final;
    if((set_tag=="wum-rap")||(set_tag=="igs-rap")||(set_tag=="gfz-rap"))return Tier::Rapid;
    //(IGS ultra-rapid is a near-real-time set too)
    if((set_tag=="wum-nrt")||(set_tag=="igs-ult"))return Tier::Nrt;
    return Tier::None;
}

QString tier_word(Tier tier)
{
    switch(tier)
    {
    case Tier::Final:return "final";
    case Tier::Rapid:return "rapid";
    case Tier::Nrt:return "preliminary";
    case Tier::None:break;
    }
    return QString();
}

QString set_tier_name(const QString &set_tag)
{
    QString w=tier_word(set_tier(set_tag));
    if(w.isEmpty())return set_plain_name(set_tag);
    w[0]=w[0].toUpper();
    return w;
}

static int tier_rank(Tier tier)
{
    switch(tier)
    {
    case Tier::Final:return 3;
    case Tier::Rapid:return 2;
    case Tier::Nrt:return 1;
    case Tier::None:break;
    }
    return 0;
}

bool tier_is_better(Tier a,Tier b)
{
    return tier_rank(a)>tier_rank(b);
}

bool cached_dcb(const QString &cache,const QDate &day)
{
    //(gnss_ppp's rule: the day's own, else the newest of the 21 before)
    if(cache.isEmpty()||!day.isValid())return false;
    for(int i=0;i<=21;i++)
    {
        const QDate d=day.addDays(-i);
        const QString doy=QString("%1").arg(d.dayOfYear(),3,10,QChar('0'));
        const QString y=QString::number(d.year());
        const QFileInfo f(cache+"/"+y+"/"+doy+"/CAS0OPSRAP_"+y+doy+"0000_01D_01D_DCB.BIA");
        if(f.isFile()&&(f.size()>0))return true;
    }
    return false;
}

QString missing_words(const QStringList &kinds,bool codes)
{
    QStringList w;
    for(const QString &k:kinds)
    {
        QString one;
        if(k=="SP3")one="orbits";
        else if(k=="CLK")one="clocks";
        else if(k=="BIA")one="code biases";
        else if(k=="ERP")one="Earth rotation";
        else one=k;
        if(codes&&(one!=k))one+=" ("+k+")";
        w<<one;
    }
    if(w.size()<=1)return w.join(QString());
    const QString last=w.takeLast();
    return w.join(", ")+" and "+last;
}

//(a better tier partly out, in the Days list: "rapid partly out (its clocks
//not yet; checked 07:05 UTC)")
static QString partly_out_text(const PartlyOut &p)
{
    //(or its servers couldn't be reached: not known whether it's out)
    if(p.unreachable)
        return tier_word(p.tier)+": its servers couldn't be reached"+
               (p.checked.isValid()?" (tried "+TimeShown::when(p.checked)+")":QString());
    QStringList in;
    if(!p.missing.isEmpty())in<<"its "+missing_words(p.missing)+" not yet";
    if(p.checked.isValid())in<<"checked "+TimeShown::when(p.checked);
    return tier_word(p.tier)+" partly out"+(in.isEmpty()?QString():" ("+in.join("; ")+")");
}

QString day_outlook(const QString &set,const QDate &day,Tier found,bool full_out,const PartlyOut &partly,const QDate &today)
{
    if(!day.isValid())return QString();
    //(when better products are roughly due, in days after the observation
    //day, as the mirrors have published them: the automatic choice's first
    //rapid set for Wuhan's near-real-time days is GFZ's, out about 15:30 UTC
    //the day after (days 326-343 on SOPAC; Wuhan's own about three days
    //behind, day 335 out 4 Dec 20:16 UTC), IGS's the next day (about 18 h
    //after the day ends), a final about two weeks on. The Days list says
    //"due about": these are publication habits, not promises)
    static constexpr int gfz_rapid_due_days=1;
    static constexpr int igs_rapid_due_days=1;
    static constexpr int final_due_days=14;
    const Tier t=set_tier(set);
    if((t!=Tier::Nrt)&&(t!=Tier::Rapid))return QString();
    const int rapid_due_days=(set=="igs-ult")?igs_rapid_due_days:gfz_rapid_due_days;
    //(more than a day past its usual one: said as late, not as still due. Until 29 December
    //2026 the list went on saying "final due about 23 Dec UTC" on the 28th,
    //of days Wuhan had left out)
    auto due=[&](const char *word,int days)
    {
        const QDate d=day.addDays(days);
        if(today.isValid()&&(today>d.addDays(1)))return QString(word)+" late (usually out by "+day_short(d,false)+")";
        return QString(word)+" due about "+day_short(d,false);
    };
    QStringList parts;
    //(the near-real-time run observing all of the day's data, out now: the
    //day is processed again on it once)
    if((t==Tier::Nrt)&&full_out&&(found==Tier::None))parts<<"fully observed run now out";
    //(a tier partly out, as the check found it, is said in its place; never
    //"now out" until it is whole)
    auto partly_is=[&](Tier x)
    {
        return (partly.tier==x)&&tier_is_better(x,t)&&tier_is_better(x,found);
    };
    if(found==Tier::Final)parts<<"final now out";
    else
    {
        if(t==Tier::Nrt)
        {
            if(found==Tier::Rapid)parts<<"rapid now out";
            else if(partly_is(Tier::Rapid))parts<<partly_out_text(partly);
            else parts<<due("rapid",rapid_due_days);
        }
        if(partly_is(Tier::Final))parts<<partly_out_text(partly);
        else parts<<due("final",final_due_days);
    }
    return parts.join("; ");
}

QString upgrade_mark(Tier current,Tier found)
{
    if(!tier_is_better(found,current))return QString();
    if(found==Tier::Final)return "final now out";
    if(found==Tier::Rapid)return "rapid now out";
    //(near-real-time is what any first run works from: nothing to announce)
    return QString();
}

//(the tier step's first part: the product, or what the run upgraded)
static QString tier_upgrade_text(const QString &set,const QString &product_file,const QString &upgraded)
{
    const QString label=product_label(set,product_file);
    if(upgraded.isEmpty())return label;
    const Tier now=set_tier(set),before=set_tier(upgraded);
    //(a better tier: "rapid now out: downloaded (replaces near-real-time)")
    if(tier_is_better(now,before))
        return tier_word(now)+" now out: downloaded (replaces "+tier_word(before)+")";
    //(the same set, a newer run: "a newer near-real-time run (5 Dec 19:00
    //UTC) downloaded", its time from the run's file name)
    if(upgraded==set)
    {
        int year=0,doy=0,hhmm=0;
        if(product_run_time(product_file,year,doy,hhmm))
        {
            const QDate d=QDate(year,1,1).addDays(doy-1);
            return QString("a newer %1 run (%2 %3:%4 UTC) downloaded").arg(tier_word(now),d.toString("d MMM"))
                .arg(hhmm/100,2,10,QChar('0')).arg(hhmm%100,2,10,QChar('0'));
        }
        return "a newer "+tier_word(now)+" run downloaded";
    }
    return label;
}

QString tier_step_text(const QString &set,const QString &product_file,const QString &upgraded,
                       const QString &notout,const QString &due,bool incomplete,
                       const QStringList &missing,const QString &unreachable)
{
    QString text=tier_upgrade_text(set,product_file,upgraded);
    //(the better set whose servers didn't answer: this one is used now, and
    //the hourly look asks for it again)
    if(!unreachable.isEmpty())
        text+="; "+set_plain_name(unreachable)+": its servers couldn't be reached, asked again later";
    //(the better tier passed over: "; rapid not out yet (due about 9 Dec UTC)",
    //"; rapid not complete yet: its clocks (CLK) aren't out yet; it's used
    //once they are")
    if(!notout.isEmpty())
    {
        QString word=tier_word(set_tier(notout));
        if(word.isEmpty())word=set_plain_name(notout);
        if(incomplete)
        {
            text+="; "+word+" not complete yet";
            if(!missing.isEmpty())
                text+=": its "+missing_words(missing,true)+" aren't out yet; it's used once they are";
        }
        else
        {
            const QDate d=QDate::fromString(due,Qt::ISODate);
            text+="; "+word+" not out yet"+(d.isValid()?" (due about "+day_short(d,false)+")":QString());
        }
    }
    return text;
}

QDateTime run_start(const QString &product_file)
{
    int year=0,doy=0,hhmm=0;
    if(!product_run_time(product_file,year,doy,hhmm))return QDateTime();
    return QDateTime(QDate(year,1,1).addDays(doy-1),QTime(hhmm/100,hhmm%100),Qt::UTC);
}

bool run_observes(const QString &product_file,const QDateTime &data_end)
{
    const QDateTime t=run_start(product_file);
    if(!t.isValid()||!data_end.isValid())return false;
    return t.addSecs((qint64)nrt_observed_hours*3600)>=data_end;
}

double predicted_hours(const Result &r,int interval_s,bool *all,bool *worked_out,double window_h,double *past_end)
{
    if(all)*all=false;
    if(worked_out)*worked_out=false;
    if(past_end)*past_end=0;
    //(all on predicted products counts as "all" only past the window: a
    //run's predicted part is used for up to WINDOW_H hours (Settings, PPP),
    //and inside it such a result is one with some predicted hours)
    auto beyond=[window_h](double past){return !(past<=window_h+1e-9);};
    //(the run's own account: what it ran on its predicted part, nought
    //when it cut it at the observed end; all, when its observed end was
    //before the data's first epoch)
    if(r.nrt_observed_until.isValid())
    {
        const double p=std::max(0.0,r.nrt_hours_predicted);
        double past=0;
        if(p>0)
        {
            if(std::isfinite(r.nrt_past_end_hours))past=std::max(0.0,r.nrt_past_end_hours);
            else if(r.last_epoch.isValid())past=std::max<qint64>(0,r.nrt_observed_until.secsTo(r.last_epoch))/3600.0;
        }
        if(past_end)*past_end=past;
        if(all)*all=(p>0)&&r.first_epoch.isValid()&&(r.first_epoch>r.nrt_observed_until)&&beyond(past);
        return p;
    }
    if(set_tier(r.set)!=Tier::Nrt)return 0;
    //(from before the guard: gnss_ppp's rule, an epoch after the run's
    //start + 24 h is on predicted products)
    const QDateTime start=run_start(r.sp3);
    if(!start.isValid()||!r.first_epoch.isValid()||!r.last_epoch.isValid())return -1;
    if(worked_out)*worked_out=true;
    const QDateTime until=start.addSecs((qint64)nrt_observed_hours*3600);
    if(r.last_epoch<=until)return 0;
    const double past=until.secsTo(r.last_epoch)/3600.0;
    if(past_end)*past_end=past;
    if(r.first_epoch>until)
    {
        if(all)*all=beyond(past);
        const double used=hours_used(r.n_epochs,interval_s);
        return (used>=0)?used:r.first_epoch.secsTo(r.last_epoch)/3600.0;
    }
    return past;
}

static double sigma_size(const Result &r)
{
    const double s=std::sqrt(r.sigma_enu[0]*r.sigma_enu[0]+r.sigma_enu[1]*r.sigma_enu[1]+r.sigma_enu[2]*r.sigma_enu[2]);
    return (std::isfinite(s)&&(s>0))?s:1e30;
}

bool result_too_short(const DayResult &d)
{
    return (d.hours>=0)&&(d.hours<min_ppp_hours);
}

int centre_order(const QString &set_tag)
{
    static const QStringList order={"cod-fin","wum-fin","gfz-rap","wum-rap","wum-nrt"};
    const int i=order.indexOf(set_tag);
    return (i<0)?order.size():i;
}

bool result_ranks_above(const DayResult &a,const DayResult &b)
{
    //(Until 9 Dec predicted products came first: none on them above some, all
    //on them last. On the user's day 342 that made 0.2 h on the 04:00 run
    //(cut at its observed end; 3.6 m out, its wet delay -6.5 m) the best over
    //1.1 h all on the 03:00 run's predicted part, which agreed with the later
    //06:00 run's 2.2 h to 6 cm. Hours of data matter far more)
    const bool sa=result_too_short(a),sb=result_too_short(b);
    if(sa!=sb)return !sa;
    if(a.tier!=b.tier)return tier_is_better(a.tier,b.tier);
    //(CODE's final before another centre's, as the automatic choice takes
    //them: the days then stay on one centre's)
    const int ca=centre_order(a.result.set),cb=centre_order(b.result.set);
    if(ca!=cb)return ca<cb;
    //(hours to a tenth, as the list shows them)
    const long ha=std::lround(a.hours*10),hb=std::lround(b.hours*10);
    if(ha!=hb)return ha>hb;
    //(fewer hours on predicted products; can't be told counts as all)
    const long pa=std::lround(((a.predicted<0)?a.hours:a.predicted)*10),pb=std::lround(((b.predicted<0)?b.hours:b.predicted)*10);
    if(pa!=pb)return pa<pb;
    const double xa=sigma_size(a.result),xb=sigma_size(b.result);
    if(xa!=xb)return xa<xb;
    if(a.disk_best!=b.disk_best)return a.disk_best;
    return a.written>b.written;
}

QString best_rule_text()
{
    return QString("The best is the one on final products (CODE's before Wuhan's), then rapid, then preliminary; then the one "
                   "with the most hours of data. One on under %1 h of data comes last.").arg(min_ppp_hours,0,'f',1);
}

QVector<DayResult> day_results(const QString &results_dir,const QDate &day,int interval_s,double window_h)
{
    QVector<DayResult> v;
    if(results_dir.isEmpty()||!day.isValid())return v;
    QStringList files;
    const QString best=result_file(results_dir,day);
    if(QFileInfo::exists(best))files<<best;
    files<<archived_results(results_dir,day);
    for(const QString &p:files)
    {
        QFile f(p);
        if(!f.open(QIODevice::ReadOnly))continue;
        DayResult d;
        QString err;
        if(!parse_result(f.readAll(),d.result,err))continue;
        d.path=p;
        d.written=QFileInfo(p).lastModified();
        d.disk_best=(p==best);
        d.tier=set_tier(d.result.set);
        d.hours=hours_used(d.result.n_epochs,interval_s);
        if((d.hours<0)&&d.result.first_epoch.isValid()&&d.result.last_epoch.isValid())
            d.hours=d.result.first_epoch.secsTo(d.result.last_epoch)/3600.0;
        d.window_h=window_h;
        d.predicted=predicted_hours(d.result,interval_s,&d.all_predicted,&d.worked_out,window_h,&d.past_end);
        d.less_sure=d.result.nrt_less_sure||
                    ((d.predicted>0)&&(d.hours>0)&&(d.predicted>gnss::ppp_predicted_share_less_sure*d.hours+1e-9));
        v.push_back(d);
    }
    std::stable_sort(v.begin(),v.end(),result_ranks_above);
    return v;
}

QString day_result_products(const DayResult &d)
{
    if(d.result.set.isEmpty())
    {
        const QString l=archived_result_label(d.path);
        return d.disk_best?QString("products not recorded"):l;
    }
    //(with what a near-real-time run covers, UTC: a 5 Dec run as 6 Dec's
    //result reads plainly)
    return product_label_cover(d.result.set,d.result.sp3);
}

QString day_result_data(const DayResult &d)
{
    QString t=(d.hours>=0)?QString("%1 h used").arg(d.hours,0,'f',1):QString("hours used unknown");
    //(and when: the span of the data used, in true UTC, the epochs' GPS time
    //less the leap seconds (until 9 Dec 2026 afternoon GPS time said as UTC);
    //the run's observed end below is a product time, on its GPS hour)
    if(d.result.first_epoch.isValid()&&d.result.last_epoch.isValid())
        t+=", "+TimeShown::range(data_utc(d.result.first_epoch),data_utc(d.result.last_epoch));
    if(d.result.nrt_observed_until.isValid()&&(d.result.nrt_hours_left_out>0))
    {
        const QString end=TimeShown::time(d.result.nrt_observed_until,false);
        const double w=d.result.nrt_window_hours;
        if(std::isfinite(w)&&(w>0))
            t+=QString(" (%1 h left out: over %2 h past the run's observed %3)")
                .arg(d.result.nrt_hours_left_out,0,'f',1).arg(w,0,'g',3).arg(end);
        else
            t+=QString(" (%1 h left out: past the run's observed %2)").arg(d.result.nrt_hours_left_out,0,'f',1).arg(end);
    }
    if(d.all_predicted)
        t+=QString(" · ALL on predicted products, to %1 h past the run's observed end (Settings uses up to %2 h)")
            .arg(d.past_end,0,'f',1).arg(d.window_h,0,'g',3)+
           (d.worked_out?QString(" (the run is observed only to %1, before the data starts)")
            .arg(TimeShown::time(run_start(d.result.sp3).addSecs((qint64)nrt_observed_hours*3600),false)):QString());
    else if(d.predicted>0)
    {
        t+=QString(" · %1 h on predicted products (up to %2 h past the run's observed end%3)")
            .arg(d.predicted,0,'f',1).arg(d.past_end,0,'f',1)
            .arg(d.worked_out?QString("; worked out from the run's start"):QString());
        if(d.less_sure)t+=": less sure (over a third of the data)";
    }
    else if(d.predicted<0)t+=" · predicted hours can't be told";
    else t+=" · none on predicted products";
    return t;
}

QString day_result_solution(const DayResult &d)
{
    //(one unit for the three: metres when any is a metre or more)
    double big=0;
    for(double x:d.result.sigma_enu)if(std::isfinite(x))big=std::max(big,std::fabs(x));
    auto m=[big](double x)
    {
        if(!std::isfinite(x))return QString("?");
        //(mm, no cm (the user, 10 Dec 2026): a decimal under 10 mm, as the
        //Result's table, whole mm above)
        if(big>=1.0)return QString("%1 m").arg(x,0,'f',2);
        return QString("%1 mm").arg(x*1e3,0,'f',(std::fabs(x)<0.00995)?1:0);
    };
    return QString("%1, σ E %2, N %3, U %4").arg(d.result.ar_state=="fixed"?QString("fixed"):QString("float"),
                                                m(d.result.sigma_enu[0]),m(d.result.sigma_enu[1]),m(d.result.sigma_enu[2]));
}

QDateTime rinex_last_epoch(const QString &file)
{
    if(file.endsWith(".gz",Qt::CaseInsensitive))return QDateTime();
    QFile f(file);
    if(!f.open(QIODevice::ReadOnly))return QDateTime();
    //(the last epoch line is near the end: the last 64 kB are read)
    const qint64 tail=64*1024;
    if(f.size()>tail)f.seek(f.size()-tail);
    const QByteArray b=f.readAll();
    int at=b.lastIndexOf("\n>");
    if(at<0)
    {
        if(!b.startsWith('>'))return QDateTime();
        at=-1;
    }
    const int end=b.indexOf('\n',at+1);
    const QString line=QString::fromLatin1(b.mid(at+1,(end<0)?-1:(end-at-1)));
    //("> 2026 12 06 18 41  0.0000000  0 18")
    const QStringList tok=line.mid(1).split(QRegularExpression("\\s+"),Qt::SkipEmptyParts);
    if(tok.size()<6)return QDateTime();
    const QDate d(tok[0].toInt(),tok[1].toInt(),tok[2].toInt());
    const QTime t(tok[3].toInt(),tok[4].toInt(),(int)tok[5].toDouble());
    if(!d.isValid()||!t.isValid())return QDateTime();
    return QDateTime(d,t,Qt::UTC);
}

QString signed_metres(double m,int decimals)
{
    if(!std::isfinite(m))return QString();
    const double limit=0.5*std::pow(10.0,-decimals);
    const double v=(std::fabs(m)<limit)?0.0:m;
    return QString("%1%2 m").arg(v>=0?"+":"").arg(v,0,'f',decimals);
}

QString reference_offsets_text(double east,double north,double up)
{
    QString t=QString("E %1, N %2").arg(signed_metres(east,3),signed_metres(north,3));
    if(std::isfinite(up))t+=QString(", U %1").arg(signed_metres(up,3));
    else t+=" (no ellipsoidal height: up not compared)";
    return t;
}

QString inter_system_biases_text(double galileo,double beidou)
{
    QStringList parts;
    if(std::isfinite(galileo))parts<<"Galileo "+signed_metres(galileo,2);
    if(std::isfinite(beidou))parts<<"BeiDou "+signed_metres(beidou,2);
    if(parts.isEmpty())return QString();
    return "Receiver clock offsets from GPS (inter-system biases): "+parts.join(", ");
}

QString sources_file(const QString &cache)
{
    return QDir(cache).filePath("sources.conf");
}

QVector<SourceRule> builtin_sources()
{
    //(gnss_ppp's own built-in list, src/gnss/sources.cpp compiled in: what
    //this build's gnss_ppp writes on first use (IGN first since the
    //2026-12-07 survey, LINZ's DEFMODEL and GEOID since P3); a copy kept
    //here had drifted twice)
    //(held first: a range-for straight over defaults().rules() would walk a
    //temporary's member after the temporary is gone)
    const gnss::Sources defs=gnss::Sources::defaults();
    QVector<SourceRule> r;
    for(const gnss::SourceRule &x:defs.rules())
        r.push_back({QString::fromStdString(x.kind),QString::fromStdString(x.set),
                     QString::fromStdString(x.tmpl)});
    return r;
}

bool sources_from_program(const QString &program,QVector<SourceRule> &rules,QString &error)
{
    rules.clear();
    error.clear();
    if(program.isEmpty())
    {
        error="gnss_ppp wasn't found";
        return false;
    }
    QProcess p;
    p.setProcessChannelMode(QProcess::SeparateChannels);
    p.setStandardInputFile(QProcess::nullDevice());
#ifdef Q_OS_WIN
    //(no console window of its own for a moment)
    p.setCreateProcessArgumentsModifier([](QProcess::CreateProcessArguments *a){a->flags|=CREATE_NO_WINDOW;});
#endif
    p.start(program,{"sources","--defaults"});
    if(!p.waitForStarted(5000))
    {
        error="can't run "+program+": "+p.errorString();
        return false;
    }
    if(!p.waitForFinished(5000))
    {
        p.kill();
        p.waitForFinished(1000);
        error=program+" didn't answer in 5 s";
        return false;
    }
    if((p.exitStatus()!=QProcess::NormalExit)||(p.exitCode()!=0))
    {
        //(a gnss_ppp from before sources --defaults: its usage, exit 1)
        error=program+" has no \"sources --defaults\" (an older build)";
        return false;
    }
    rules=parse_sources(p.readAllStandardOutput(),error);
    if(rules.isEmpty())
    {
        error=program+"'s list: "+error;
        return false;
    }
    return true;
}

QVector<SourceRule> default_sources()
{
    //(the gnss_ppp the tab runs, asked once a session (again if the program
    //changes): its list is the one it writes, so Restore defaults can't
    //drift from it. The list compiled in when it can't be asked)
    static QString asked;
    static QDateTime asked_time;
    static QVector<SourceRule> answer;
    const QString program=find_program();
    if(program.isEmpty())return builtin_sources();
    const QDateTime t=QFileInfo(program).lastModified();
    if((program!=asked)||(t!=asked_time))
    {
        QVector<SourceRule> r;
        QString err;
        answer=sources_from_program(program,r,err)?r:QVector<SourceRule>();
        asked=program;
        asked_time=t;
    }
    return answer.isEmpty()?builtin_sources():answer;
}

bool retired_sources(const QVector<SourceRule> &rules)
{
    std::vector<gnss::SourceRule> v;
    for(const SourceRule &x:rules)v.push_back({x.kind.toStdString(),x.set.toStdString(),x.tmpl.toStdString()});
    return gnss::Sources::retired_defaults(v);
}

QVector<SourceRule> parse_sources(const QByteArray &text,QString &error)
{
    QVector<SourceRule> r;
    error.clear();
    const QStringList lines=QString::fromUtf8(text).split('\n');
    int no=0;
    for(const QString &raw:lines)
    {
        no++;
        const QString t=raw.trimmed();
        if(t.isEmpty()||t.startsWith('#'))continue;
        gnss::SourceRule x;
        if(!gnss::Sources::parse_line(t.toStdString(),x))continue;      //(gnss_ppp skips it too)
        const QString tmpl=QString::fromStdString(x.tmpl);
        if(tmpl.contains("://")&&tmpl.contains(QRegularExpression("\\s")))
        {
            error=QString("line %1: a URL can't contain spaces").arg(no);
            return {};
        }
        r.push_back({QString::fromStdString(x.kind),QString::fromStdString(x.set),tmpl});
    }
    if(r.isEmpty())
    {
        error="the file has no sources";
        return {};
    }
    return r;
}

QByteArray sources_text(const QVector<SourceRule> &rules)
{
    //(gnss_ppp's own way of writing the file, comment and all, so the two
    //write the same file)
    std::vector<gnss::SourceRule> v;
    for(const SourceRule &x:rules)v.push_back({x.kind.toStdString(),x.set.toStdString(),x.tmpl.toStdString()});
    gnss::Sources s;
    s.set_rules(v);
    return QByteArray::fromStdString(s.text());
}

QVector<SourceRule> load_sources_file(const QString &cache,QString &error)
{
    error.clear();
    const QString path=sources_file(cache);
    if(cache.isEmpty()||!QFileInfo::exists(path))return default_sources();
    QFile f(path);
    if(!f.open(QIODevice::ReadOnly))
    {
        error="can't read "+path+" ("+f.errorString()+")";
        return default_sources();
    }
    const QVector<SourceRule> r=parse_sources(f.readAll(),error);
    //(the old built-in list, never edited: today's defaults, as gnss_ppp
    //replaces it on its next run)
    if(retired_sources(r))return default_sources();
    if(r.isEmpty())return default_sources();
    //(a group as an older built-in list had it, never edited, shown as
    //today's (WUM's near-real-time runs SOPAC's HTTPS first, since 11
    //December); then a file from before a kind or set was added (LINZ's
    //marks since 7 December, GFZ's rapid since 11 December): its default
    //rules shown at its end. gnss_ppp does both to the file on its next run)
    std::vector<gnss::SourceRule> v;
    for(const SourceRule &x:r)v.push_back({x.kind.toStdString(),x.set.toStdString(),x.tmpl.toStdString()});
    std::vector<std::string> changed;
    gnss::Sources::upgrade_groups(v,changed);
    for(const gnss::SourceRule &x:gnss::Sources::missing_added(v))v.push_back(x);
    QVector<SourceRule> out;
    for(const gnss::SourceRule &x:v)
        out.push_back({QString::fromStdString(x.kind),QString::fromStdString(x.set),QString::fromStdString(x.tmpl)});
    return out;
}

bool save_sources_file(const QString &cache,const QVector<SourceRule> &rules,QString &error)
{
    error.clear();
    if(cache.isEmpty())
    {
        error="no cache folder: the sources file lives in it";
        return false;
    }
    const QString path=sources_file(cache);
    QDir().mkpath(QFileInfo(path).absolutePath());
    QSaveFile f(path);
    if(!f.open(QIODevice::WriteOnly)||(f.write(sources_text(rules))<0)||!f.commit())
    {
        error="couldn't write "+path+": "+f.errorString();
        return false;
    }
    return true;
}

// ---------------------------------------------------------------- datums

//(the points' datum names, as the comparison reads them: NZGD2000, ITRF2020
//(and IGS20, its IGS realisation), WGS84; empty: not known)
static QString datum_kind(const QString &datum)
{
    const QString u=datum.trimmed().toUpper();
    if(u.startsWith("NZGD2000"))return "NZGD2000";
    if(u.startsWith("ITRF2020")||(u=="IGS20")||(u=="IGB20")||(u=="IGC20"))return "ITRF2020";
    if(u.startsWith("WGS84")||u.startsWith("WGS 84"))return "WGS84";
    return QString();
}

//(an epoch in a sentence, as the times are shown: "6 Dec 2026 09:20 UTC,
//2026.930", local time in brackets if chosen, "6 Dec 2026 09:20 UTC (6 Dec
//22:20 NZDT), 2026.930")
static QString epoch_words(const QDateTime &t)
{
    if(!t.isValid())return "an unknown epoch";
    return QString("%1, %2").arg(TimeShown::date_time(t,false)).arg(decimal_year(t),0,'f',3);
}

//(a point's offsets from the reference at the reference: east, north, up;
//no up without the reference's height)
static void offsets_from(double x,double y,double z,double lat,double lon,double h,Comparison &c)
{
    double e=0,n=0,u=0;
    geodesy::ecef_to_enu(x,y,z,lat,lon,std::isfinite(h)?h:0.0,e,n,u);
    c.east=e;
    c.north=n;
    c.up=std::isfinite(h)?u:qQNaN();
    c.ok=true;
}

Comparison compare(const Result &r,const Reference &ref,const MovedReference *moved)
{
    Comparison c;
    if(!std::isfinite(ref.lat)||!std::isfinite(ref.lon))
    {
        c.note="The reference has no position.";
        return c;
    }
    const QString kind=datum_kind(ref.datum);
    const QDateTime when=result_epoch(r);
    auto as_itrf=[&]
    {
        offsets_from(r.xyz[0],r.xyz[1],r.xyz[2],ref.lat,ref.lon,ref.h,c);
        c.datum="ITRF2020";
    };
    if(kind=="NZGD2000")
    {
        if(r.have_nzgd2000)
        {
            double x=0,y=0,z=0;
            geodesy::lla_to_ecef(r.nz_lat,r.nz_lon,r.nz_h,x,y,z);
            offsets_from(x,y,z,ref.lat,ref.lon,ref.h,c);
            c.datum="NZGD2000";
            c.same_datum=true;
            c.note=QString("Both in NZGD2000: the result's from its ITRF2020 at its epoch by LINZ's deformation model%1.")
                .arg(r.model_version.isEmpty()?QString():" "+r.model_version);
            return c;
        }
        as_itrf();
        const QString why=!r.datum_note.isEmpty()?r.datum_note
            :(r.have_datums?QString("none was given")
                           :QString("it was processed before results had one: process the day again"));
        c.note="The result has no NZGD2000 position ("+why+"), so its ITRF2020 is compared: the offsets include "
               "the datum's difference (about a metre in New Zealand now).";
        return c;
    }
    if((kind=="ITRF2020")||(kind=="WGS84"))
    {
        const QString as=(kind=="WGS84")?QString(" WGS84 is taken as ITRF2020, which it follows within a few tens of mm."):QString();
        if(!ref.epoch.isValid()||!when.isValid())
        {
            as_itrf();
            c.note="The reference's epoch isn't known, so it's compared as it is (in New Zealand the ground moves "
                   "about 50 mm a year in ITRF2020)."+as;
            return c;
        }
        const double days=std::fabs((double)ref.epoch.msecsTo(when))/86400000.0;
        if(days<=1.0)
        {
            as_itrf();
            c.same_datum=true;
            c.note="Both in ITRF2020 at the same epoch."+as;
            return c;
        }
        if(r.have_nzgd2000)
        {
            //(the reference moved to the result's epoch through NZGD2000:
            //the plate's motion and the model's earthquakes)
            c.need_move=true;
            c.move_from=ref.epoch.toUTC();
            c.move_to=when.toUTC();
            c.datum="ITRF2020";
            if(moved&&moved->ok)
            {
                double lat=0,lon=0,h=0;
                geodesy::ecef_to_lla(moved->xyz[0],moved->xyz[1],moved->xyz[2],lat,lon,h);
                offsets_from(r.xyz[0],r.xyz[1],r.xyz[2],lat,lon,std::isfinite(ref.h)?h:qQNaN(),c);
                c.same_datum=true;
                c.note="Both in ITRF2020 at the result's epoch: the reference moved there from "+epoch_words(ref.epoch)+
                       " by LINZ's deformation model."+as;
                return c;
            }
            if(moved)
            {
                as_itrf();
                c.note=QString("The reference couldn't be moved to the result's epoch (%1), so the offsets include "
                               "%2 years of the ground's motion.").arg(moved->error).arg(days/365.25,0,'f',1)+as;
                return c;
            }
            c.waiting=true;
            c.note="Moving the reference from "+epoch_words(ref.epoch)+" to the result's epoch...";
            return c;
        }
        as_itrf();
        c.note=QString("The reference's epoch is %1 years from the result's, and there's no deformation model here to "
                       "move it with: the offsets include the ground's motion.").arg(days/365.25,0,'f',1)+as;
        return c;
    }
    as_itrf();
    c.note="Its datum ("+(ref.datum_text.isEmpty()?QString("not said"):ref.datum_text)+
                ") isn't known here, so it's compared with the result's ITRF2020 as it is.";
    return c;
}

QStringList datum_move_args(const QString &cache,const Reference &ref,const QDateTime &from,const QDateTime &to)
{
    double x=0,y=0,z=0;
    geodesy::lla_to_ecef(ref.lat,ref.lon,std::isfinite(ref.h)?ref.h:0.0,x,y,z);
    return {"--cache",cache,"--cache-only","--no-geoid",
            "--xyz",QString::number(x,'f',4),QString::number(y,'f',4),QString::number(z,'f',4),
            "--epoch",from.toUTC().toString("yyyy-MM-ddTHH:mm:ss"),
            "--to-epoch",to.toUTC().toString("yyyy-MM-ddTHH:mm:ss"),"--json"};
}

MovedReference parse_datum_move(const QByteArray &json)
{
    MovedReference m;
    //(the one JSON line; the downloads' words go to stderr)
    QJsonParseError pe;
    const QJsonDocument doc=QJsonDocument::fromJson(json.trimmed(),&pe);
    if((pe.error!=QJsonParseError::NoError)||!doc.isObject())
    {
        m.error="gnss_datum's answer isn't JSON";
        return m;
    }
    const QJsonObject o=doc.object();
    if(o.contains("error"))
    {
        m.error=o.value("error").toString();
        return m;
    }
    const QJsonArray xyz=o.value("moved").toObject().value("xyz").toArray();
    if(xyz.size()!=3)
    {
        m.error="gnss_datum's answer has no moved position";
        return m;
    }
    for(int i=0;i<3;i++)
    {
        m.xyz[i]=number(xyz[i]);
        if(!std::isfinite(m.xyz[i]))
        {
            m.error="gnss_datum's moved position isn't numbers";
            return m;
        }
    }
    m.ok=true;
    return m;
}

static DatumFile datum_file_of(const QJsonObject &o)
{
    DatumFile f;
    f.kind=o.value("kind").toString();
    f.file=o.value("file").toString();
    f.path=o.value("path").toString();
    f.source=o.value("source").toString();
    f.cached=o.value("cached").toBool();
    f.loaded=o.value("loaded").toBool();
    if(o.value("bytes").isDouble())f.bytes=(qint64)o.value("bytes").toDouble();
    const QDateTime d=QDateTime::fromString(o.value("downloaded").toString(),Qt::ISODate);
    if(d.isValid())f.downloaded=d.toUTC();
    f.name=o.value("name").toString();
    f.version=o.value("version").toString();
    f.release_date=o.value("release_date").toString();
    f.reason=o.value("reason").toString();
    f.grid=o.value("grid").toString();
    f.error=o.value("error").toString();
    for(const QJsonValue &v:o.value("versions").toArray())f.versions<<v.toString();
    const QJsonObject s=o.value("server").toObject();
    if(!s.isEmpty())
    {
        f.asked=true;
        f.answered=s.value("answered").toBool();
        if(s.value("bytes").isDouble())f.server_bytes=(qint64)s.value("bytes").toDouble();
        const QDateTime sd=QDateTime::fromString(s.value("date").toString(),Qt::ISODate);
        if(sd.isValid())f.server_date=sd.toUTC();
        f.state=s.value("state").toString();
        if(f.error.isEmpty())f.error=s.value("error").toString();
    }
    else if(!f.cached)f.state="not-cached";
    f.verdict=o.value("verdict").toString();
    f.action=o.value("action").toString();
    return f;
}

bool parse_datum_files(const QByteArray &json,DatumFile &model,DatumFile &geoid,QString &error)
{
    QJsonParseError pe;
    const QJsonDocument doc=QJsonDocument::fromJson(json.trimmed(),&pe);
    if((pe.error!=QJsonParseError::NoError)||!doc.isObject())
    {
        error="gnss_datum's answer isn't JSON";
        return false;
    }
    const QJsonObject o=doc.object();
    if(o.contains("error"))
    {
        error=o.value("error").toString();
        return false;
    }
    if(!o.value("model").isObject())
    {
        error="gnss_datum's answer has no model";
        return false;
    }
    model=datum_file_of(o.value("model").toObject());
    geoid=o.value("geoid").isObject()?datum_file_of(o.value("geoid").toObject()):DatumFile();
    return true;
}

QString datum_file_text(const DatumFile &f)
{
    auto size=[](qint64 b)
    {
        return (b>=1000000)?QString("%1 MB").arg(b/1e6,0,'f',1):QString("%1 kB").arg(b/1e3,0,'f',0);
    };
    if(!f.cached)return "Not downloaded yet: it's fetched when a result in New Zealand first needs it.";
    QStringList parts;
    if(f.loaded&&!f.version.isEmpty())
    {
        QString v="version "+f.version;
        const QDate rd=QDate::fromString(f.release_date,Qt::ISODate);
        if(rd.isValid())v+=" (released "+rd.toString("d MMM yyyy")+")";
        parts<<v;
    }
    if(f.loaded&&!f.grid.isEmpty())parts<<f.grid;
    if(f.bytes>=0)parts<<size(f.bytes);
    //(its UTC day, local's in brackets if chosen; until 9 Dec 2026 the local
    //date alone)
    if(f.downloaded.isValid())parts<<"downloaded "+TimeShown::text(f.downloaded,"d MMM yyyy");
    QString t=parts.join(", ");
    if(!f.loaded&&!f.error.isEmpty())t+=". It doesn't load: "+f.error;
    return t.isEmpty()?QString():t[0].toUpper()+t.mid(1)+(t.endsWith('.')?"":".");
}

QString nzgd2000_heading()
{
    return "NZGD2000, no epoch";
}

QString nzgd2000_note(const QString &epoch_text)
{
    const QString from=epoch_text.trimmed().isEmpty()?QString("the day's position"):"the "+epoch_text.trimmed()+" position";
    return "NZGD2000 coordinates don't move with time (reference epoch 2000.0), so they have no date: they were converted from "+
           from+" by LINZ's deformation model.";
}

}
