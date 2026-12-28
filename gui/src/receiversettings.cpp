#include "receiversettings.h"

#include "timeshown.h"

#include "../../src/gnss/datums.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QProcess>
#include <QRegularExpression>
#include <QSettings>
#include <QStandardPaths>
#include <algorithm>
#include <cmath>
#include <type_traits>

#ifdef Q_OS_WIN
#include <windows.h>
#include <wincrypt.h>
#endif

//every setting with its name in the GUI's settings ("run/...")
template<class S,class F> static void each(S &s,F &&f)
{
    f("program",s.program);
    f("port",s.port);
    f("input",s.input);
    f("rf_mhz",s.rf_mhz);
    f("bias_t",s.bias_t);
    f("lna",s.lna);
    f("agc",s.agc);
    f("agc_dbfs",s.agc_dbfs);
    f("gr",s.gr);
    f("bandwidth_khz",s.bandwidth_khz);
    f("rate_khz",s.rate_khz);
    f("serial",s.serial);
    f("rtl_rf_mhz",s.rtl_rf_mhz);
    f("rtl_bias_t",s.rtl_bias_t);
    f("rtl_gain_auto",s.rtl_gain_auto);
    f("rtl_gain",s.rtl_gain);
    f("rtl_rate_msps",s.rtl_rate_msps);
    f("rtl_serial",s.rtl_serial);
    f("lc29h_port",s.lc29h_port);
    f("lc29h_baud",s.lc29h_baud);
    f("lc29h_record",s.lc29h_record);
    f("file",s.file);
    f("file_offset",s.file_offset);
    f("raw",s.raw);
    f("tcp",s.tcp);
    f("format",s.format);
    f("rate_msps",s.rate_msps);
    f("sim_seconds",s.sim_seconds);
    f("realtime",s.realtime);
    f("seconds",s.seconds);
    f("tuner_offset",s.tuner_offset);
    f("gps",s.gps);
    f("galileo",s.galileo);
    f("beidou",s.beidou);
    f("qzss",s.qzss);
    f("l1c",s.l1c);
    f("sbas",s.sbas);
    f("sbas_service_area",s.sbas_service_area);
    f("approx",s.approx);
    f("time",s.time);
    f("almanac",s.almanac);
    f("nav",s.nav);
    f("cold",s.cold);
    f("dynamics",s.dynamics);
    f("fix_rate",s.fix_rate);
    f("solver",s.solver);
    f("elevation_mask",s.elevation_mask);
    f("cn0_mask",s.cn0_mask);
    f("elevation_hysteresis",s.elevation_hysteresis);
    f("cn0_hysteresis",s.cn0_hysteresis);
    f("smoothing",s.smoothing);
    f("iono",s.iono);
    f("cn0_deficit",s.cn0_deficit);
    f("fix_gps",s.fix_gps);
    f("fix_galileo",s.fix_galileo);
    f("fix_beidou",s.fix_beidou);
    f("ref",s.ref);
    f("obs",s.obs);
    f("obs_daily",s.obs_daily);
    f("obs_daily_on",s.obs_daily_on);
    f("obs_daily_interval",s.obs_daily_interval);
    f("nav_out",s.nav_out);
    f("nav_out_version",s.nav_out_version);
    f("nmea",s.nmea);
    f("sbas_log",s.sbas_log);
    f("csv_dir",s.csv_dir);
    f("obs_interval",s.obs_interval);
    f("nmea_tcp",s.nmea_tcp);
    f("nmea_tcp_port",s.nmea_tcp_port);
    f("nmea_tcp_listen",s.nmea_tcp_listen);
    f("nmea_extra",s.nmea_extra);
    f("state_dir",s.state_dir);
    f("no_state",s.no_state);
    f("ntrip",s.ntrip);
    f("ntrip_port",s.ntrip_port);
    f("ntrip_listen",s.ntrip_listen);
    f("ntrip_require_password",s.ntrip_require_password);
    f("ntrip_mount",s.ntrip_mount);
    f("ntrip_user",s.ntrip_user);
    f("ntrip_relay",s.ntrip_relay);
    f("ntrip_relay_mount",s.ntrip_relay_mount);
    //(ntrip_password: load_secret and save_secret)
    f("rtcm_file",s.rtcm_file);
    f("radio_out",s.radio_out);
    f("radio_out_port",s.radio_out_port);
    f("radio_out_baud",s.radio_out_baud);
    f("radio_rate",s.radio_rate);
    f("radio_rate_bps",s.radio_rate_bps);
    f("radio_eph",s.radio_eph);
    f("radio_whole",s.radio_whole);
    f("radio_from",s.radio_from);
    f("radio_all_signals",s.radio_all_signals);
    f("rtcm_msm",s.rtcm_msm);
    f("rtcm_station",s.rtcm_station);
    f("rtcm_eph_gps",s.rtcm_eph_gps);
    f("rtcm_eph_qzss",s.rtcm_eph_qzss);
    f("rtcm_eph_gal",s.rtcm_eph_gal);
    f("rtcm_eph_bds",s.rtcm_eph_bds);
    f("base_from",s.base_from);
    f("base",s.base);
    f("base_datum",s.base_datum);
    f("base_point",s.base_point);
    f("base_point_name",s.base_point_name);
    f("base_survey",s.base_survey);
    f("rtk",s.rtk);
    f("rtk_source",s.rtk_source);
    f("radio_in_port",s.radio_in_port);
    f("radio_in_baud",s.radio_in_baud);
    f("rtk_host",s.rtk_host);
    f("rtk_port",s.rtk_port);
    f("rtk_mount",s.rtk_mount);
    f("rtk_user",s.rtk_user);
    //(rtk_password: load_secret and save_secret)
    f("rtk_gga",s.rtk_gga);
    f("rtk_record",s.rtk_record);
    f("rtk_file",s.rtk_file);
    f("rtk_mode",s.rtk_mode);
    f("rtk_float_only",s.rtk_float_only);
    f("rtk_max_km",s.rtk_max_km);
    f("rtk_max_km2",s.rtk_max_km2);
    f("rtk_bie",s.rtk_bie);
    f("rtk_datum",s.rtk_datum);
    f("fixed_loops",s.fixed_loops);
    f("no_vector",s.no_vector);
    f("octave_loops",s.octave_loops);
    f("no_bit_prediction",s.no_bit_prediction);
    f("keep_repeats",s.keep_repeats);
    f("narrow_channel_search",s.narrow_channel_search);
    f("ca_half_reset",s.ca_half_reset);
    f("ca_half_bits_on",s.ca_half_bits_on);
    f("ca_half_bits",s.ca_half_bits);
    f("ca_half_tlm",s.ca_half_tlm);
    f("threads",s.threads);
    f("extra",s.extra);
}

//------------------------------------------------- the passwords at rest

//(DPAPI one way or the other, this Windows user's key and no prompt; the
//stand-in elsewhere when a test asks for it)
static bool crypt_blob(bool seal,const QByteArray &in,QByteArray &out)
{
#ifdef Q_OS_WIN
    //(the program's old name, for good: what's sealed with it opens only with it)
    static const char extra[]="gnss_receiver gnss_gui";
    DATA_BLOB a{(DWORD)in.size(),(BYTE*)const_cast<char*>(in.constData())};
    DATA_BLOB e{(DWORD)(sizeof(extra)-1),(BYTE*)const_cast<char*>(extra)};
    DATA_BLOB b{0,nullptr};
    const BOOL ok=seal?CryptProtectData(&a,L"gnss_gui",&e,nullptr,nullptr,CRYPTPROTECT_UI_FORBIDDEN,&b)
                      :CryptUnprotectData(&a,nullptr,&e,nullptr,nullptr,CRYPTPROTECT_UI_FORBIDDEN,&b);
    if(!ok)return false;
    out=QByteArray((const char*)b.pbData,(int)b.cbData);
    SecureZeroMemory(b.pbData,b.cbData);
    LocalFree(b.pbData);
    return true;
#else
    if(qEnvironmentVariable("GNSS_GUI_TEST_PROTECT")!="1")return false;
    //(the tests' stand-in: reversed, behind a tag; nothing secret about it)
    if(seal)
    {
        out="T1";
        for(int i=(int)in.size()-1;i>=0;i--)out+=in[i];
        return true;
    }
    if(!in.startsWith("T1"))return false;
    out.clear();
    for(int i=(int)in.size()-1;i>=2;i--)out+=in[i];
    return true;
#endif
}

bool ReceiverSettings::protect_secret(const QString &plain,QString &stored)
{
    QByteArray blob;
    if(!crypt_blob(true,plain.toUtf8(),blob))return false;
    stored=QString::fromLatin1(blob.toBase64());
    return true;
}

bool ReceiverSettings::unprotect_secret(const QString &stored,QString &plain)
{
    const QByteArray::FromBase64Result b=QByteArray::fromBase64Encoding(stored.toLatin1(),QByteArray::AbortOnBase64DecodingErrors);
    if(!b)return false;
    QByteArray out;
    if(!crypt_blob(false,*b,out))return false;
    plain=QString::fromUtf8(out);
    return true;
}

//(a password from the settings (in the "run" group): the protected copy if
//there is one and it opens; else the plain one (an older GUI's, or this
//system's when it can't protect), which is then protected where it can be,
//the plain one removed only once the protected one opens to the same text)
static void load_secret(QSettings &st,const QString &key,QString &value)
{
    const QString pk=key+"_protected";
    if(st.contains(pk))
    {
        QString plain;
        if(ReceiverSettings::unprotect_secret(st.value(pk).toString(),plain))
        {
            value=plain;
            return;
        }
        //(one that won't open (another Windows user's, a registry copied
        //from elsewhere): the plain one, if there's one too)
    }
    if(!st.contains(key))return;
    value=st.value(key).toString();
    if(value.isEmpty())return;
    QString stored,back;
    if(ReceiverSettings::protect_secret(value,stored)&&ReceiverSettings::unprotect_secret(stored,back)&&(back==value))
    {
        st.setValue(pk,stored);
        st.remove(key);
    }
}

static void save_secret(QSettings &st,const QString &key,const QString &value)
{
    const QString pk=key+"_protected";
    QString stored,back;
    if(!value.isEmpty()&&ReceiverSettings::protect_secret(value,stored)&&
       ReceiverSettings::unprotect_secret(stored,back)&&(back==value))
    {
        st.setValue(pk,stored);
        st.remove(key);
        return;
    }
    //(empty, or this system can't protect it: as it is, in a file only its
    //owner can read)
    st.setValue(key,value);
    st.remove(pk);
}

void ReceiverSettings::secure_settings_file()
{
#ifndef Q_OS_WIN
    QSettings st;
    const QString f=st.fileName();
    if(f.isEmpty())return;
    const QFileInfo fi(f);
    if(!fi.exists())
    {
        //(made empty first, so nothing is ever in it while others can read it)
        QDir().mkpath(fi.absolutePath());
        QFile nf(f);
        if(!nf.open(QIODevice::WriteOnly|QIODevice::Append))return;
        nf.close();
    }
    QFile::setPermissions(f,QFileDevice::ReadOwner|QFileDevice::WriteOwner);
#endif
}

void ReceiverSettings::load()
{
    QSettings st;
    st.beginGroup("run");
    each(*this,[&](const char *k,auto &v)
    {
        using T=std::decay_t<decltype(v)>;
        if(st.contains(k))v=st.value(k).template value<T>();
    });
    load_secret(st,"ntrip_password",ntrip_password);
    load_secret(st,"rtk_password",rtk_password);
    //(settings from before the switch had its own key: a folder meant on)
    if(!st.contains("obs_daily_on"))obs_daily_on=!obs_daily.isEmpty();
}

std::function<bool(const QString &,ReceiverSettings::BasePoint &)> ReceiverSettings::point_lookup;

QList<ReceiverSettings::DatumChoice> ReceiverSettings::datum_choices()
{
    return {{"NZGD2000","NZGD2000"},{"WGS84","WGS84 now / ITRF2020"},{"ITRF2014","ITRF2014"},{"ITRF2008","ITRF2008"},
            {"ITRF2005","ITRF2005"},{"ITRF2000","ITRF2000"}};
}

QString ReceiverSettings::datum_name(const QString &d)
{
    const QString t=d.trimmed();
    if(t.isEmpty()||(t=="auto"))return QString();
    const gnss::DatumDef *dd=gnss::datum_find(t.toStdString());
    return dd?QString::fromStdString(dd->name):QString();
}

bool ReceiverSettings::base_given(QString &position,QString &datum) const
{
    position.clear();
    datum.clear();
    if(base_from=="point")
    {
        BasePoint p;
        if(base_point.isEmpty()||!point_lookup||!point_lookup(base_point,p)||!p.has_height)return false;
        position=p.text;
        datum=datum_name(p.datum);
        return true;
    }
    if((base_from=="survey")||base.trimmed().isEmpty())return false;
    position=base.trimmed();
    datum=datum_name(base_datum);
    return true;
}

QString ReceiverSettings::obs_daily_default()
{
    return QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath("gnss_rinex");
}

QString ReceiverSettings::obs_daily_dir() const
{
    return obs_daily.trimmed().isEmpty()?obs_daily_default():obs_daily.trimmed();
}

void ReceiverSettings::save() const
{
    secure_settings_file();
    QSettings st;
    st.beginGroup("run");
    each(*this,[&](const char *k,const auto &v){st.setValue(k,QVariant::fromValue(v));});
    save_secret(st,"ntrip_password",ntrip_password);
    save_secret(st,"rtk_password",rtk_password);
}

static QString num(double x)
{
    return QString::number(x,'g',12);
}

QStringList ReceiverSettings::args() const
{
    QStringList a;
    //the input
    if(input=="sdrplay")
    {
        a<<"--sdrplay";
        if(std::fabs(rf_mhz-1575.92)>1e-7)a<<"--rf"<<num(rf_mhz*1e6);
        if(bias_t)a<<"--bias-t";
        if(lna!=3)a<<"--lna"<<QString::number(lna);
        if(!agc)a<<"--gr"<<QString::number(gr);
        else if(agc_dbfs!=-30)a<<"--agc-dbfs"<<QString::number(agc_dbfs);
        if(bandwidth_khz!=8000)a<<"--bandwidth"<<QString::number(bandwidth_khz);
        if(rate_khz!=8000)a<<"--sdrplay-rate"<<num(rate_khz*1e3);
        if(!serial.trimmed().isEmpty())a<<"--sdrplay-serial"<<serial.trimmed();
    }
    else if(input=="rtlsdr")
    {
        a<<"--rtlsdr";
        if(std::fabs(rtl_rf_mhz-1575.42)>1e-7)a<<"--rf"<<num(rtl_rf_mhz*1e6);
        if(rtl_bias_t)a<<"--bias-t";
        if(!rtl_gain_auto)a<<"--rtl-gain"<<num(rtl_gain);
        if(std::fabs(rtl_rate_msps-2.4)>1e-9)a<<"--rtl-rate"<<num(rtl_rate_msps*1e6);
        if(!rtl_serial.trimmed().isEmpty())a<<"--rtl-serial"<<rtl_serial.trimmed();
    }
    else if(input=="lc29h")
    {
        a<<"--lc29h"<<lc29h_port.trimmed();
        if(lc29h_baud!=115200)a<<"--lc29h-baud"<<QString::number(lc29h_baud);
        if(!lc29h_record.isEmpty())a<<"--lc29h-record"<<lc29h_record;
    }
    else if(input=="file")
    {
        a<<"--file"<<file;
        if(file_offset>0)a<<"--offset"<<num(file_offset);
    }
    else if(input=="raw")a<<"--raw"<<raw<<"--format"<<format<<"--rate"<<num(rate_msps*1e6);
    else if(input=="tcp")a<<"--tcp"<<tcp.trimmed()<<"--format"<<format<<"--rate"<<num(rate_msps*1e6);
    else if(input=="sim")a<<"--sim"<<"--sim-duration"<<num(sim_seconds);
    if(realtime&&((input=="file")||(input=="raw")||(input=="sim")))a<<"--realtime";
    if(seconds>0)a<<"--seconds"<<num(seconds);
    if(!tuner_offset.trimmed().isEmpty())a<<"--tuner-offset"<<tuner_offset.trimmed();
    //the satellites
    a<<"--search"<<"all";
    if(!gps)a<<"--no-gps";
    if(!galileo)a<<"--no-galileo";
    if(!beidou)a<<"--no-beidou";
    if(!qzss)a<<"--no-qzss";
    if(!l1c)a<<"--l1c"<<"off";
    if(!sbas.trimmed().isEmpty()&&(sbas.trimmed()!="auto"))a<<"--sbas"<<sbas.trimmed();
    if(!sbas_service_area)a<<"--sbas-service-area"<<"off";
    if(!approx.trimmed().isEmpty())a<<"--approx"<<approx.trimmed();
    if(!time.trimmed().isEmpty())a<<"--time"<<time.trimmed();
    if(!almanac.isEmpty())a<<"--almanac"<<almanac;
    if(!nav.isEmpty())a<<"--nav"<<nav;
    if(cold)a<<"--cold";
    //the positions
    a<<"--dynamics"<<dynamics;
    if(fix_rate>1)a<<"--fix-rate"<<QString::number(fix_rate);
    if(solver=="graphic")a<<"--graphic";
    else if(solver=="least-squares")a<<"--no-kalman";
    if(!(fix_gps&&fix_galileo&&fix_beidou))
    {
        QStringList f;
        if(fix_gps)f<<"gps";
        if(fix_galileo)f<<"gal";
        if(fix_beidou)f<<"bds";
        a<<"--fix-systems"<<f.join(',');
    }
    if(elevation_mask!=5)a<<"--elevation-mask"<<num(elevation_mask);
    if(cn0_mask!=20)a<<"--cn0-mask"<<num(cn0_mask);
    if(elevation_hysteresis!=2)a<<"--elevation-hysteresis"<<num(elevation_hysteresis);
    if(cn0_hysteresis!=2)a<<"--cn0-hysteresis"<<num(cn0_hysteresis);
    if(smoothing!=100)a<<"--smoothing"<<num(smoothing);
    if(iono!="auto")a<<"--iono"<<iono;
    if(cn0_deficit)a<<"--cn0-deficit";
    if(!ref.trimmed().isEmpty())a<<"--ref"<<ref.trimmed();
    //what it writes
    if(!obs.isEmpty()||obs_daily_on)
    {
        if(!obs.isEmpty())a<<"--obs"<<obs;
        //(RINEX 3.05 daily files, one a GPS day, every 30 s unless their
        //own interval says otherwise: not the observations file's)
        if(obs_daily_on)
        {
            a<<"--obs-daily"<<obs_daily_dir();
            if(obs_daily_interval!=30)a<<"--obs-daily-interval"<<num(obs_daily_interval);
        }
        if(!obs.isEmpty()&&(obs_interval!=1))a<<"--obs-interval"<<num(obs_interval);
    }
    if(!nav_out.isEmpty())
    {
        a<<"--nav-out"<<nav_out;
        if(nav_out_version==4)a<<"--nav-out-version"<<"4";
    }
    if(!nmea.isEmpty())
    {
        a<<"--nmea"<<nmea;
        if(nmea_extra)a<<"--nmea-extra";
    }
    //(NMEA over TCP, for a phone's QField: on this computer only unless an
    //address is set)
    if(nmea_tcp)a<<"--nmea-tcp"<<nmea_tcp_arg();
    if(!sbas_log.isEmpty())a<<"--sbas-log"<<sbas_log;
    if(!csv_dir.isEmpty())a<<"--out"<<csv_dir;
    if(no_state)a<<"--no-state";
    else a<<"--state"<<input_state_dir();
    //an RTCM base station
    if(ntrip)
    {
        //(the address it listens on, when not every address: an IPv6 one
        //in brackets)
        const QString host=ntrip_listen.trimmed();
        if(host.isEmpty())a<<"--ntrip-caster"<<QString::number(ntrip_port);
        else a<<"--ntrip-caster"<<((host.contains(':')&&!host.startsWith('['))?"["+host+"]":host)+":"+QString::number(ntrip_port);
        if(ntrip_require_password)a<<"--ntrip-require-password";
        if(!ntrip_mount.trimmed().isEmpty()&&(ntrip_mount.trimmed()!="GNSS"))a<<"--ntrip-mount"<<ntrip_mount.trimmed();
        //(its password in the environment: GNSS_NTRIP_CASTER_PASSWORD)
        if(!ntrip_user.isEmpty()||!ntrip_password.isEmpty())a<<"--ntrip-user"<<(ntrip_password.isEmpty()?ntrip_user+":":ntrip_user);
        //(the Corrections page's caster passed on as another mountpoint: its
        //--ntrip-client below, with RTK or for this alone)
        if(relay_on())a<<"--ntrip-relay-mount"<<relay_mount_name();
    }
    if(!rtcm_file.isEmpty())a<<"--rtcm"<<rtcm_file;
    //(the radio: the same stream, compact, at the link's pace)
    if(radio_out)
    {
        a<<"--compact-out"<<"serial:"+radio_out_port.trimmed().section(' ',0,0)+"@"+QString::number(radio_out_baud);
        a<<"--compact-rate"<<radio_rate_arg();
        if(!radio_eph)a<<"--compact-eph"<<"off";
        if(radio_whole)a<<"--compact-whole";
        //(the Corrections page's caster's stream, not ours: its --ntrip-client
        //below, with RTK or for this alone)
        if(radio_corrections())
        {
            a<<"--compact-from"<<"corrections";
            if(radio_all_signals)a<<"--compact-signals"<<"all";
        }
    }
    if(base_on())
    {
        if(rtcm_msm!=4)a<<"--rtcm-msm"<<QString::number(rtcm_msm);
        if(rtcm_station!=0)a<<"--rtcm-station"<<QString::number(rtcm_station);
        if(!(rtcm_eph_gps&&rtcm_eph_qzss&&rtcm_eph_gal&&!rtcm_eph_bds))
        {
            QStringList e;
            if(rtcm_eph_gps)e<<"gps";
            if(rtcm_eph_qzss)e<<"qzss";
            if(rtcm_eph_gal)e<<"gal";
            if(rtcm_eph_bds)e<<"bds";
            a<<"--rtcm-eph"<<(e.isEmpty()?QString("none"):e.join(','));
        }
        //(its position and the datum it's in: a survey point's own, or as
        //typed. Surveyed: none passed, the receiver says its own fixes',
        //WGS84 now)
        QString pos,datum;
        if(base_given(pos,datum))
        {
            a<<"--base"<<pos;
            if(!datum.isEmpty())a<<"--base-datum-out"<<datum;
        }
        if(base_survey!=600)a<<"--base-survey"<<num(base_survey);
    }
    //RTK (the caster's user and password in the environment)
    if(rtk)
    {
        if(rtk_source=="file")a<<"--base-rtcm"<<rtk_file;
        else if(rtk_source=="radio")a<<"--compact-in"<<"serial:"+radio_in_port.trimmed().section(' ',0,0)+"@"+QString::number(radio_in_baud);
        else
        {
            a<<"--ntrip-client"<<QString("%1:%2/%3").arg(rtk_host.trimmed()).arg(rtk_port).arg(rtk_mount.trimmed());
            if(rtk_gga)a<<"--ntrip-gga";
            if(!rtk_record.isEmpty())a<<"--ntrip-record"<<rtk_record;
        }
        if(rtk_mode!="auto")a<<"--rtk"<<rtk_mode;
        //(the base's datum, when it's chosen: Automatic leaves it to the
        //receiver, LINZ's NZGD2000 or what the base announces)
        const QString rd=datum_name(rtk_datum);
        if(!rd.isEmpty())a<<"--base-datum"<<rd;
        if(rtk_float_only)a<<"--rtk-float-only";
        else if(!rtk_bie)a<<"--rtk-bie"<<"off";
        //(the distance guard's limits, when not the receiver's own 10 and 15
        //km: 1 to 30 km, as the Settings page has them)
        auto km=[](double v,double d){return std::isfinite(v)?std::clamp(v,1.0,rtk_max_km_most):d;};
        const double k1=km(rtk_max_km,10),k2=km(rtk_max_km2,15);
        if((k1!=10)||(k2!=15))a<<"--rtk-max-km"<<num(k1)+","+num(k2);
    }
    //(corrections off but the caster passing them on, or the radio sending
    //them: the Corrections page's caster for that alone, with the datum
    //chosen there for its clients; Automatic: LINZ's NZGD2000, as the
    //receiver knows it)
    else if(relay_on()||radio_corrections())
    {
        a<<"--ntrip-client"<<QString("%1:%2/%3").arg(rtk_host.trimmed()).arg(rtk_port).arg(rtk_mount.trimmed())<<"--ntrip-relay-only";
        const QString rd=datum_name(rtk_datum);
        if(!rd.isEmpty())a<<"--base-datum"<<rd;
    }
    //tracking
    if(fixed_loops)a<<"--fixed-loops";
    if(no_vector)a<<"--no-vector";
    if(octave_loops)a<<"--octave-loops";
    if(no_bit_prediction)a<<"--no-bit-prediction";
    if(keep_repeats)a<<"--keep-repeats";
    if(narrow_channel_search)a<<"--narrow-channel-search"<<"on";
    if(ca_half_reset)a<<"--ca-half-reset";
    if(ca_half_bits_on)a<<"--ca-half-bits"<<QString::number(qBound(20,ca_half_bits,40));
    if(ca_half_tlm)a<<"--ca-half-tlm";
    if(threads>0)a<<"--threads"<<QString::number(threads);
    a<<QProcess::splitCommand(extra);
    //and to the GUI
    a<<"--gui-port"<<QString::number(port)<<"--quiet";
    return a;
}

QString ReceiverSettings::radio_rate_arg() const
{
    if(radio_rate=="custom")return QString::number(radio_rate_bps,'f',(radio_rate_bps==std::floor(radio_rate_bps))?0:1);
    return radio_rate.isEmpty()?QString("air-2.4k"):radio_rate;
}

QString ReceiverSettings::relay_mount_name() const
{
    const QString m=ntrip_relay_mount.trimmed();
    return m.isEmpty()?rtk_mount.trimmed():m;
}

QString ReceiverSettings::nmea_tcp_arg() const
{
    //(this computer only: the port alone, the receiver's default; an IPv6
    //address in brackets)
    const QString h=nmea_tcp_listen.trimmed();
    if(h.isEmpty()||(h=="127.0.0.1"))return QString::number(nmea_tcp_port);
    return ((h.contains(':')&&!h.startsWith('['))?"["+h+"]":h)+":"+QString::number(nmea_tcp_port);
}

QProcessEnvironment ReceiverSettings::environment() const
{
    QProcessEnvironment e=QProcessEnvironment::systemEnvironment();
    e.remove("GNSS_NTRIP_CASTER_PASSWORD");
    e.remove("GNSS_NTRIP_USER");
    e.remove("GNSS_NTRIP_PASSWORD");
    if(ntrip&&!ntrip_password.isEmpty())e.insert("GNSS_NTRIP_CASTER_PASSWORD",ntrip_password);
    if((rtk&&(rtk_source=="caster"))||relay_on()||radio_corrections())
    {
        if(!rtk_user.isEmpty())e.insert("GNSS_NTRIP_USER",rtk_user);
        if(!rtk_password.isEmpty())e.insert("GNSS_NTRIP_PASSWORD",rtk_password);
    }
    return e;
}

QString ReceiverSettings::problem() const
{
    if(!gps&&!galileo&&!beidou)return "There are no systems to track: tick GPS, Galileo or BeiDou (Satellites).";
    if(!((gps&&fix_gps)||(galileo&&fix_galileo)||(beidou&&fix_beidou)))return "None of the systems tracked are used for the positions (Positions).";
    if((input=="file")&&file.isEmpty())return "Choose the recording to play (Input).";
    if((input=="file")&&!QFileInfo(file).isFile())return "There's no recording "+file+" (Input).";
    if((input=="raw")&&raw.isEmpty())return "Choose the raw IQ file (Input).";
    if((input=="tcp")&&!tcp.contains(':'))return "The TCP server needs host:port (Input).";
    if((input=="lc29h")&&lc29h_port.trimmed().isEmpty())return "Choose the LC29H's serial port (Input).";
    if((iono=="dual")&&(input!="lc29h"))return "The ionosphere measured from two bands needs a module with them: an LC29H (Positions).";
    if(!no_state&&!state_dir.isEmpty()&&QFileInfo(state_dir).exists()&&!QFileInfo(state_dir).isDir())return state_dir+" isn't a folder (Output).";
    if(ntrip&&ntrip_mount.trimmed().contains(QRegularExpression("[^A-Za-z0-9_.-]")))return "The mountpoint is letters, digits, _ . and - (Base station).";
    if(ntrip&&ntrip_user.contains(':'))return "The NTRIP user can't have a : in it (Base station).";
    if(ntrip&&ntrip_require_password&&ntrip_password.isEmpty())
        return "The caster is set to need a password and has none: set its user and password, or untick Require a password (Base station).";
    if(ntrip&&ntrip_listen.trimmed().contains(QRegularExpression("[\\s/]")))return "The caster's listen address is one address, 127.0.0.1 say (Base station).";
    if(base_on()&&(base_from!="point")&&(base_from!="survey")&&!base.trimmed().isEmpty()&&(base.split(',').size()!=3))return "The base's position is LAT,LON,H (Base station).";
    if(radio_out&&radio_out_port.trimmed().isEmpty())return "Choose the radio's serial port (Base station: Send corrections to a radio).";
    if(radio_out&&(radio_rate=="custom")&&!(radio_rate_bps>=5))return "The radio link's capacity is 5 bytes a second or more (Base station).";
    if(rtk&&(rtk_source=="radio")&&radio_in_port.trimmed().isEmpty())return "Choose the radio's serial port (Corrections: From our base's radio).";
    if(rtk&&(rtk_source=="radio")&&radio_out&&(radio_in_port.trimmed().section(' ',0,0)==radio_out_port.trimmed().section(' ',0,0)))
        return "The radio's port can't both send corrections and take them (Base station, Corrections).";
    //(a survey point chosen for the base: there still, with a height)
    if(base_on()&&(base_from=="point"))
    {
        BasePoint p;
        const QString n=base_point_name.isEmpty()?QString("chosen"):"\""+base_point_name+"\"";
        if(base_point.isEmpty())return "Choose the survey point the base's antenna is at, or type its position (Base station).";
        if(point_lookup&&!point_lookup(base_point,p))
            return "The base's survey point "+n+" isn't in the survey points now: choose another, or type its position (Base station).";
        if(point_lookup&&!p.has_height)return "The base's survey point "+n+" has no height: choose one with a height, or type its position (Base station).";
    }
    if(nmea_tcp&&nmea_tcp_listen.trimmed().contains(QRegularExpression("[\\s/]")))return "NMEA over TCP listens on one address: 127.0.0.1, * or one of this computer's (Output).";
    if(nmea_tcp&&ntrip&&(nmea_tcp_port==ntrip_port))return QString("NMEA over TCP and the NTRIP caster can't both have port %1 (Output, Base station).").arg(nmea_tcp_port);
    if(nmea_tcp&&(nmea_tcp_port==port))return QString("NMEA over TCP can't have port %1: the GUI talks to the receiver on it (Output, Program).").arg(nmea_tcp_port);
    if(rtk&&(rtk_source=="file")&&!QFileInfo(rtk_file).isFile())return "Choose the recorded RTCM file for the corrections (Corrections).";
    //(the caster passing on the corrections: from the Corrections page's
    //caster, a single base's, under a name of its own)
    if(relay_on()&&(rtk_source=="file"))
        return "The caster passes on the corrections from an NTRIP caster: choose From an NTRIP caster (Corrections), or untick Also pass on the corrections (Base station).";
    if(relay_on()&&rtk_gga)
        return "The caster can't pass on corrections made for this receiver's position (Send where the receiver is, Corrections): a single base's only.";
    if(relay_on()&&relay_mount_name().contains(QRegularExpression("[^A-Za-z0-9_.-]")))return "The mount point the corrections are passed on as is letters, digits, _ . and - (Base station).";
    if(relay_on()&&!relay_mount_name().isEmpty()&&(relay_mount_name()==(ntrip_mount.trimmed().isEmpty()?QString("GNSS"):ntrip_mount.trimmed())))
        return "The corrections passed on need a mount point of their own, not the caster's own (Base station).";
    //(the radio sending the corrections it's connected to: the Corrections
    //page's caster's, a single base's)
    if(radio_corrections()&&rtk&&(rtk_source!="caster"))
        return "The radio sends the corrections from an NTRIP caster: choose From an NTRIP caster (Corrections), or send this receiver's measurements (Base station, Radio).";
    if(radio_corrections()&&rtk_gga)
        return "The radio can't send corrections made for this receiver's position (Send where the receiver is, Corrections): a single base's only.";
    const bool client=(rtk&&(rtk_source=="caster"))||relay_on()||radio_corrections();
    if(client&&rtk_host.trimmed().isEmpty())return "The corrections' caster needs its address (Corrections).";
    if(client&&rtk_mount.trimmed().isEmpty())return "Choose the base station's mount point (Corrections).";
    if(client&&rtk_mount.trimmed().contains(QRegularExpression("[^A-Za-z0-9_.-]")))return "The mount point is letters, digits, _ . and - (Corrections).";
    //(LINZ's caster takes no one without a login: refused, the receiver would
    //wait 5 minutes between tries, saying so only in the Log)
    if(client&&rtk_host.contains("linz.govt.nz",Qt::CaseInsensitive)&&rtk_user.trimmed().isEmpty())
        return "LINZ's caster needs your PositioNZ-RT user name and password (Corrections).";
    if(find_program().isEmpty())return "Can't find gnss_receiver: set where it is (Program).";
    return QString();
}

QString ReceiverSettings::find_program() const
{
    auto ok=[](const QString &p){const QFileInfo f(p);return f.isFile()&&f.isExecutable();};
    if(!program.isEmpty())return ok(program)?program:QString();
    const QString app=QCoreApplication::applicationDirPath();
    //(beside the GUI first: findExecutable adds Windows' .exe, which the
    //unzipped package's gnss_receiver.exe needs; then on PATH)
    for(const QString &p:{QStandardPaths::findExecutable("gnss_receiver",{app}),QStandardPaths::findExecutable("gnss_receiver"),
                          QDir::cleanPath(app+"/../../src/build/gnss_receiver"),QDir::homePath()+"/git/gps/src/build/gnss_receiver"})
        if(!p.isEmpty()&&ok(p))return p;
    return QString();
}

QString ReceiverSettings::quote_arg(const QString &a)
{
    static const QRegularExpression plain("^[A-Za-z0-9_./:,=+@%-]+$");
    if(!a.isEmpty()&&plain.match(a).hasMatch())return a;
    return "'"+QString(a).replace("'","'\\''")+"'";
}

QStringList ReceiverSettings::redacted(const QStringList &args)
{
    QStringList r=args;
    for(int i=1;i<r.size();i++)
        if((r[i-1]=="--ntrip-user")&&r[i].contains(':'))r[i]=r[i].left(r[i].indexOf(':'))+":...";
    return r;
}

QString ReceiverSettings::quoted(const QString &program,const QStringList &args)
{
    QStringList q;
    for(const QString &s:QStringList(program)+args)q<<quote_arg(s);
    return q.join(' ');
}

QString ReceiverSettings::state_base() const
{
    return state_dir.trimmed().isEmpty()?QDir::homePath()+"/.gnss_receiver":QDir::cleanPath(state_dir.trimmed());
}

QString ReceiverSettings::state_input() const
{
    if(input=="sdrplay")return serial.trimmed().isEmpty()?QString("sdrplay"):"sdrplay-"+serial.trimmed();
    if(input=="rtlsdr")return rtl_serial.trimmed().isEmpty()?QString("rtlsdr"):"rtlsdr-"+rtl_serial.trimmed();
    if(input=="lc29h")return "lc29h";
    if((input=="file")||(input=="raw")||(input=="tcp")||(input=="sim"))return input;
    return "other";
}

QString ReceiverSettings::input_state_dir() const
{
    return state_base()+"/"+state_input();
}

QStringList ReceiverSettings::state_files()
{
    return {"last_fix.txt","ephemerides.rnx","almanac_gps.txt","almanac_gal.txt","almanac_bds.txt","sbas_geo.txt","base_position.txt"};
}

QStringList ReceiverSettings::device_keys()
{
    return {"oscillator_offset_hz","lo_minus_sample_clock_hz","galileo_minus_gps_m","beidou_minus_gps_m","qzss_minus_gps_m","l1c_minus_ca_m","l1c_satellite_m"};
}

void ReceiverSettings::prepare_state(QString &note) const
{
    note.clear();
    if(no_state)return;
    const QString dir=input_state_dir();
    if(QFileInfo::exists(dir))return;
    QDir().mkpath(dir);
    if(input!="sdrplay")return;
    int n=0;
    for(const QString &f:state_files())
    {
        const QString from=state_base()+"/"+f;
        if(QFileInfo(from).isFile()&&QFile::copy(from,dir+"/"+f))n++;
    }
    if(n)note=QString("this SDRplay's state, %1, starts as a copy of the one in %2 (from before each input had its own; that's left as it was)").arg(dir,state_base());
}

//------------------------------------------------------------------ MapSettings

MapSettings MapSettings::load()
{
    QSettings st;
    MapSettings m;
    m.track_points=qBound(track_min,st.value("map/track_points",track_default).toInt(),track_max);
    m.drawn_points=qBound(drawn_min,st.value("map/drawn_points",drawn_default).toInt(),drawn_max);
    //(one it doesn't know: the default, Automatic)
    const QString d=st.value("map/datum","auto").toString();
    m.datum=((d=="auto")||datums().contains(d))?d:QString("auto");
    m.marks=st.value("map/marks",false).toBool();
    m.local_too=TimeShown::saved_choice(st);
    //(the LINZ Data Service's API key, kept as the passwords are: protected
    //on Windows, a plain one an older GUI saved protected now)
    load_secret(st,"map/lds_key",m.lds_key);
    //(and LINZ Basemaps' key, the same way)
    load_secret(st,"map/basemaps_key",m.basemaps_key);
    return m;
}

QStringList MapSettings::datums()
{
    //(the datum framework's views, src/gnss/datums.h: New Zealand's six
    //first, as they always were, then ITRF2008/2005/2000 as at today, UTM
    //and the plate-fixed frames)
    QStringList l;
    for(const gnss::DatumView &v:gnss::datum_views())l<<QString::fromStdString(v.key);
    return l;
}

DatumSettings DatumSettings::load()
{
    DatumSettings d;
    d.auto_download=QSettings().value("datums/auto_download",true).toBool();
    return d;
}

void DatumSettings::save() const
{
    QSettings().setValue("datums/auto_download",auto_download);
}

void MapSettings::save() const
{
    ReceiverSettings::secure_settings_file();
    QSettings st;
    st.setValue("map/track_points",qBound(track_min,track_points,track_max));
    st.setValue("map/drawn_points",qBound(drawn_min,drawn_points,drawn_max));
    st.setValue("map/datum",((datum=="auto")||datums().contains(datum))?datum:QString("auto"));
    st.setValue("map/marks",marks);
    st.setValue(TimeShown::key,local_too);
    //(the earlier "Show times in" gone: the choice is under its new key)
    st.remove(TimeShown::old_key);
    //(the key: kept as the passwords are (protected on Windows, in the
    //owner's 0600 file elsewhere), an empty one not at all)
    if(lds_key.trimmed().isEmpty())
    {
        st.remove("map/lds_key");
        st.remove("map/lds_key_protected");
    }
    else save_secret(st,"map/lds_key",lds_key.trimmed());
    if(basemaps_key.trimmed().isEmpty())
    {
        st.remove("map/basemaps_key");
        st.remove("map/basemaps_key_protected");
    }
    else save_secret(st,"map/basemaps_key",basemaps_key.trimmed());
}

//------------------------------------------------------------- SurveySettings

SurveySettings SurveySettings::load()
{
    QSettings st;
    SurveySettings s;
    const double a=st.value("survey/antenna_height",0.0).toDouble();
    s.antenna_height=std::isfinite(a)?qBound(0.0,a,antenna_max):0.0;
    const double t=st.value("survey/tolerance_mm",tolerance_default).toDouble();
    s.tolerance_mm=std::isfinite(t)?qBound(tolerance_min,t,tolerance_max):tolerance_default;
    s.backups=qBound(0,st.value("survey/backups",backups_default).toInt(),backups_max);
    return s;
}

void SurveySettings::save() const
{
    QSettings st;
    st.setValue("survey/antenna_height",qBound(0.0,antenna_height,antenna_max));
    st.setValue("survey/tolerance_mm",qBound(tolerance_min,tolerance_mm,tolerance_max));
    st.setValue("survey/backups",qBound(0,backups,backups_max));
}
