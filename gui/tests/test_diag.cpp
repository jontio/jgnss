//gnss_gui_diag_tests: the diagnostic report (Help, Save a diagnostic
//report...), offscreen, in a folder of the test's own: HOME and the XDG
//folders there, Qt's test folders, the settings an INI file there. Nothing
//of the user's is read, and nothing goes to the network.
//
//Every kind of secret is planted (the caster's and LINZ's passwords and user
//names, plain and protected; the LDS key; a password typed in More options;
//a URL's user and password; a token under a key added later; the receiver's
//password variable; the LINZ login file) and an exact place (a public
//example of LINZ's in Wellington) in every form it's written in
//(decimal degrees in pairs and by name, NMEA, ECEF, NZTM2000, degrees
//minutes and seconds, the map's centre, RTK's line from the base). The
//zip is read back (zip_archive.h) and its bytes searched: no secret in any
//form (as typed, base64 at every alignment, hex, percent- and JSON-encoded,
//the protected blobs), the place only with Include exact positions ticked.
//And the zip writer, the scrubber's rules one by one, the self-test (the
//product folder written to, the LINZ login set or not and never its value,
//the caster not asked), the window's list and its default, the time.

#include "diagdialog.h"
#include "diagreport.h"
#include "geodesy.h"
#include "ntriptest.h"
#include "receiversettings.h"
#include "zipwriter.h"
#include "../../src/gnss/zip_archive.h"

#include <QApplication>
#include <QCheckBox>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QMap>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QStandardPaths>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTreeWidget>
#include <QUrl>

#include <cmath>
#include <cstdio>

#ifdef Q_OS_UNIX
#include <unistd.h>
#endif

static int failures=0;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

//(a public example of LINZ's, in Wellington)
static const double LAT=-41.284944213,LON=174.774752252,H=48.532;

//(the secrets, each with characters that encode differently)
static const QString RTK_PASS="Lz7-pass!word#2026";
static const QString CASTER_PASS="Cstr-Pw:9x/41 \"q\"";
static const QString LDS_KEY="0f1e2d3c4b5a69788796a5b4c3d2e1f0";
static const QString RTK_USER="survey.person@example.org";
static const QString CASTER_USER="base_admin_77";
static const QString EXTRA_USER="typed_user_55",EXTRA_PASS="Typed-Secret-9931";
static const QString URL_USER="ftpperson",URL_PASS="Ftp-Pass-8832x";
static const QString TOKEN="Tok-Secret-5521p";
static const QString ENV_PASS="Env-Secret-7710q";
static const QString LOGIN_FILE_SECRET="LinzFile-Secret-6620z";
static const QString PLAIN_RTK_PASS="Plain-Linz-Pass-4412",PLAIN_CASTER_PASS="Plain-Caster-3301",PLAIN_LDS="plain-lds-key-778899aa";
//(LINZ Basemaps' keys, as its page makes them: c and a ULID; made up)
static const QString BASEMAPS_KEY="c01kq3v7w2x9y8z6a5b4c3d2e1f",PLAIN_BASEMAPS="c01kq3v7w2x9y8z6a5b4c3dplain";

static void write(const QString &path,const QByteArray &data)
{
    QDir().mkpath(QFileInfo(path).absolutePath());
    QFile f(path);
    if(!f.open(QIODevice::WriteOnly))
    {
        std::fprintf(stderr,"can't write %s\n",qPrintable(path));
        ++failures;
        return;
    }
    f.write(data);
}

static QString deg(double v,int d)
{
    return QString::number(v,'f',d);
}

//(an NMEA sentence with its checksum)
static QString sentence(const QString &body)
{
    unsigned x=0;
    for(const QChar c:body)x^=(unsigned)(c.unicode()&0xff);
    return "$"+body+"*"+QString("%1").arg(x,2,16,QChar('0')).toUpper();
}

static bool checksum_ok(const QString &s)
{
    const int a=(int)s.indexOf('$'),b=(int)s.indexOf('*');
    if((a<0)||(b<a))return false;
    unsigned x=0;
    for(const QChar c:s.mid(a+1,b-a-1))x^=(unsigned)(c.unicode()&0xff);
    return s.mid(b+1,2).toUpper()==QString("%1").arg(x,2,16,QChar('0')).toUpper();
}

static QString nmea_lat(double lat)
{
    const double a=std::fabs(lat),d=std::floor(a);
    return QString("%1%2").arg((int)d,2,10,QChar('0')).arg((a-d)*60,10,'f',7,QChar('0'));
}

static QString nmea_lon(double lon)
{
    const double a=std::fabs(lon),d=std::floor(a);
    return QString("%1%2").arg((int)d,3,10,QChar('0')).arg((a-d)*60,10,'f',7,QChar('0'));
}

static double world_x(double lon){return (lon+180.0)/360.0*256.0;}
static double world_y(double lat)
{
    const double s=std::sin(lat*M_PI/180.0);
    return (0.5-std::log((1+s)/(1-s))/(4*M_PI))*256.0;
}

//(the forms a secret mustn't be found in: as Scrubber looks for them, and
//worked out here again independently)
static QStringList secret_forms(const QString &s)
{
    QStringList f;
    const QByteArray u=s.toUtf8();
    f<<s<<QString::fromLatin1(u.toBase64())<<QString::fromLatin1(u.toBase64(QByteArray::Base64UrlEncoding))
     <<QString::fromLatin1(u.toHex())<<QString::fromLatin1(u.toHex()).toUpper()<<QString::fromLatin1(QUrl::toPercentEncoding(s));
    //(inside a longer base64 text: what's left of it whatever comes before)
    for(const QByteArray &before:{QByteArray("x"),QByteArray("xy"),QByteArray("xyz")})
    {
        const QByteArray b=(before+u+"!").toBase64();
        //(the characters decided by the secret alone: after those the prefix
        //touches, before those the "!" touches)
        const int from=(int)((before.size()*8+5)/6),to=(int)(((before.size()+u.size())*8)/6);
        if(to-from>=6)f<<QString::fromLatin1(b.mid(from,to-from));
    }
    return f;
}

struct Zip
{
    QByteArray raw;                 //(the zip's bytes)
    QByteArray all;                 //(its bytes, then each member's name and contents)
    QMap<QString,QByteArray> files;
};

static Zip unzip(const QByteArray &zip)
{
    Zip z;
    z.raw=zip;
    z.all=zip;
    gnss::ZipArchive za;
    std::string err;
    if(!za.open_memory(std::string(zip.constData(),(size_t)zip.size()),err))
    {
        std::fprintf(stderr,"FAIL: the zip can't be read: %s\n",err.c_str());
        ++failures;
        return z;
    }
    for(const std::string &n:za.names())
    {
        std::string out;
        if(!za.read(n,out,err))
        {
            std::fprintf(stderr,"FAIL: %s can't be read: %s\n",n.c_str(),err.c_str());
            ++failures;
            continue;
        }
        const QByteArray b=QByteArray::fromStdString(out);
        z.files.insert(QString::fromStdString(n),b);
        z.all+="\n"+QByteArray::fromStdString(n)+"\n"+b;
    }
    return z;
}

static void absent(const Zip &z,const QString &what,const QStringList &forms)
{
    for(const QString &f:forms)
    {
        if(f.size()<4)continue;
        if(z.all.contains(f.toUtf8()))
        {
            ++failures;
            std::fprintf(stderr,"FAIL: %s is in the zip as \"%s\"\n",qPrintable(what),qPrintable(f));
            for(auto it=z.files.begin();it!=z.files.end();++it)
                if(it.value().contains(f.toUtf8()))std::fprintf(stderr,"  in %s\n",qPrintable(it.key()));
        }
    }
}

//(the place's forms, finer than about 1 km: decimal degrees to 3 decimals or
//more, rounded or cut; NMEA's minutes; ECEF and NZTM to the metre; the
//map's centre; RTK's line from the base; degrees minutes and seconds)
static QStringList place_forms(double ex,double ey,double ez)
{
    QStringList f;
    for(int d=3;d<=9;d++)
    {
        f<<deg(LAT,d)<<deg(LON,d);
        const double p=std::pow(10.0,d);
        f<<deg(std::trunc(LAT*p)/p,d)<<deg(std::trunc(LON*p)/p,d);
    }
    f<<nmea_lat(LAT).left(7)<<nmea_lon(LON).left(8);         //(ddmm.mm, dddmm.mm: 20 m)
    for(const double c:{ex,ey,ez})f<<QString::number(std::trunc(c),'f',0)<<QString::number(c,'f',1);
    f<<"5427345"<<"1748890";                                  //(the NZTM2000 planted)
    f<<deg(world_x(LON),3)<<deg(world_y(LAT),3);              //(the map's centre)
    f<<"3000.12"<<"4000.45"<<"80.78"<<"5001.1"<<"5.2 km";     //(the line from the base)
    f<<"17'5.80";                                             //(degrees minutes and seconds)
    f.removeDuplicates();
    return f;
}

//(the settings, the files and the window's inputs, planted)
static diag::Inputs plant(const QString &home,bool protect)
{
    if(protect)qputenv("GNSS_GUI_TEST_PROTECT","1");
    else qunsetenv("GNSS_GUI_TEST_PROTECT");
    {
        QSettings st;
        st.clear();
        st.sync();
    }
    const QString place=QString("%1,%2,%3").arg(deg(LAT,9),deg(LON,9),deg(H,3));
    ReceiverSettings s;
    s.input="lc29h";
    s.lc29h_port="/dev/ttyUSB7";
    s.rtk=true;
    s.rtk_host="positionz-rt.linz.govt.nz";
    s.rtk_mount="WGTN00NZL0";
    s.rtk_user=RTK_USER;
    s.rtk_password=protect?RTK_PASS:PLAIN_RTK_PASS;
    s.ntrip=true;
    s.ntrip_user=CASTER_USER;
    s.ntrip_password=protect?CASTER_PASS:PLAIN_CASTER_PASS;
    s.extra="--ntrip-user "+EXTRA_USER+":"+EXTRA_PASS;
    s.approx=place;
    s.ref=place;
    s.base=place+"msl";
    s.state_dir=home+"/state";
    s.obs_daily=home+"/rinex";
    s.obs_daily_on=true;
    s.nmea=home+"/out.nmea";
    s.program=home+"/no_receiver_here";
    s.save();
    MapSettings m=MapSettings::load();
    m.lds_key=protect?LDS_KEY:PLAIN_LDS;
    m.basemaps_key=protect?BASEMAPS_KEY:PLAIN_BASEMAPS;
    m.save();
    {
        QSettings st;
        st.setValue("map/cx",world_x(LON));
        st.setValue("map/cy",world_y(LAT));
        st.setValue("map/pin_lat",LAT);
        st.setValue("map/pin_lon",LON);
        st.setValue("ppp/cache_dir",home+"/products");
        st.setValue("ppp/station_dir",home+"/rinex");
        st.setValue("ppp/station_same",true);
        st.setValue("ppp/mirror","ftp://"+URL_USER+":"+URL_PASS+"@mirror.example.net/{file}");
        st.setValue("cloud/api_token",TOKEN);
        st.setValue("window/geometry",QByteArray("\x01\x02\x03",3));
        if(!protect)
        {
            //(Linux's way, and an older GUI's: plain in the file)
            st.setValue("run/rtk_password",PLAIN_RTK_PASS);
            st.setValue("run/ntrip_password",PLAIN_CASTER_PASS);
            st.setValue("map/lds_key",PLAIN_LDS);
            st.setValue("map/basemaps_key",PLAIN_BASEMAPS);
        }
        st.sync();
    }
    qputenv("GNSS_NTRIP_PASSWORD",ENV_PASS.toUtf8());
    double x=0,y=0,z=0;
    geodesy::lla_to_ecef(LAT,LON,H,x,y,z);
    //the state
    write(home+"/state/lc29h/last_fix.txt",QString("position %1 %2 %3\ntime 2447 345678.000\noscillator_offset_hz 741.1 2447 76836 12\n")
                                           .arg(deg(LAT,9),deg(LON,9),deg(H,3)).toUtf8());
    write(home+"/state/lc29h/base_position.txt",QString("position_ecef %1 %2 %3\nlla %4 %5 %6\nhow surveyed\n")
                                                .arg(x,0,'f',4).arg(y,0,'f',4).arg(z,0,'f',4).arg(deg(LAT,9),deg(LON,9),deg(H,3)).toUtf8());
    write(home+"/state/sdrplay/rtk_known.txt",QString("position %1 %2 %3\n").arg(deg(LAT,9),deg(LON,9),deg(H,4)).toUtf8());
    write(home+"/state/sdrplay/ephemerides.rnx","     3.04           N: GNSS NAV DATA    M: MIXED            RINEX VERSION / TYPE\n");
    write(home+"/state/linz_ntrip",("user:"+LOGIN_FILE_SECRET+"\n").toUtf8());
    //the logs
    const QString gga=sentence(QString("GPGGA,123519.00,%1,S,%2,E,4,12,0.6,48.5,M,12.4,M,1.0,0000").arg(nmea_lat(LAT),nmea_lon(LON)));
    const QString rmc=sentence(QString("GNRMC,123519.00,A,%1,S,%2,E,0.01,0.0,081226,,,D").arg(nmea_lat(LAT),nmea_lon(LON)));
    QStringList log;
    log<<"gnss_receiver 2026-12-08T00:00:00Z abc1234"
       <<QString("RTCM base position (surveyed): %1 %2 %3 (ECEF %4 %5 %6)").arg(deg(LAT,9),deg(LON,9),deg(H,3)).arg(x,0,'f',4).arg(y,0,'f',4).arg(z,0,'f',4)
       <<QString("median solution lat=%1 lon=%2 height=48.5m").arg(deg(LAT,7),deg(LON,7))
       <<QString("  lat %1 lon %2 h 48.5319 m (the model's east +0.0123 north -0.0456 up +0.0011 m)").arg(deg(LAT,9),deg(LON,9))
       <<gga<<rmc
       <<"started (process 1234): gnss_receiver --lc29h /dev/ttyUSB7 --ntrip-user "+CASTER_USER+":... --approx "+place
       <<"Authorization: Basic "+QString::fromLatin1((RTK_USER+":"+RTK_PASS).toUtf8().toBase64())
       <<"a bug printed it: "+RTK_PASS+", base64 "+QString::fromLatin1(RTK_PASS.toUtf8().toBase64())+", hex "+QString::fromLatin1(RTK_PASS.toUtf8().toHex())
       <<"the caster's in hex: "+QString::fromLatin1(CASTER_PASS.toUtf8().toHex()).toUpper()+" and URL "+QString::fromLatin1(QUrl::toPercentEncoding(CASTER_PASS))
       <<"embedded: QQ"+QString::fromLatin1(("xy"+LDS_KEY+"zz").toUtf8().toBase64())+"QQ"
       <<"a tile: https://basemaps.example/v1/tiles/aerial/WebMercatorQuad/19/1/2.jpeg?api="+(protect?BASEMAPS_KEY:PLAIN_BASEMAPS)
       <<"X-LINZ-Api-Key: "+(protect?BASEMAPS_KEY:PLAIN_BASEMAPS)
       <<"GNSS_NTRIP_PASSWORD="+ENV_PASS
       <<"the mirror: ftp://"+URL_USER+":"+URL_PASS+"@mirror.example.net/igs/x.sp3.gz"
       <<"N 5427345.678, E 1748890.123 (NZTM2000)"
       <<"RTK fixed: 24 DD ambiguities, ratio 5.1, 5.2 km from the base"
       <<QString::fromUtf8("the mark: 41°17'5.80\"S 174°46'29.11\"E")
       <<"the daily files: "+home+"/Documents/gnss_rinex"
       <<"connected to 127.0.0.1:7790, Qt 6.2.4, oscillator 741.1 Hz, pr 21456789.123";
    //(and a long run's 2.5 MB more, the place in its debug lines: its start
    //and end kept, the time measured on it)
    QByteArray body=(log.join('\n')+"\n").toUtf8();
    for(int i=0;body.size()<2500000;i++)
        body+=QString("t %1.0: EP %2 mode 4 dd 12 na 14 s0 1.0 ratio 12.30 float %3 %4 48.532 sd 0.004 0.004 0.010 G07 C/N0 45.1 el 45 az 120\n")
              .arg(1000+i).arg(345678+i).arg(deg(LAT+(i%7)*1e-7,9),deg(LON-(i%5)*1e-7,9)).toUtf8();
    write(home+"/logs/receiver.log",body);
    write(home+"/logs/receiver.old.log",QString("position %1,%2\n").arg(deg(LAT,6),deg(LON,6)).toUtf8());
    write(home+"/logs/ppp.log",QString("NZGD2000 at the day's mean epoch:\n  lat %1 lon %2 h 48.5319 m\n").arg(deg(LAT,9),deg(LON,9)).toUtf8());
    write(home+"/out.nmea",(gga+"\n"+rmc+"\n").toUtf8());
    //a PPP result, products and RINEX
    write(home+"/products/results/RESULT_2026340.json",
          QString("{\"solution\": {\"xyz\": [%1, %2, %3], \"sigma_enu\": [0.004000, 0.005000, 0.010000], \"date\": \"2026-12-06\"}, "
                  "\"extra\": {\"marker_xyz\": [%1, %2, %3]}, \"datums\": {\"nzgd2000\": {\"lat\": %4, \"lon\": %5, \"h\": 48.5319, "
                  "\"deformation_enu\": [0.0123, -0.0456, 0.0011]}}}\n")
          .arg(x,0,'f',6).arg(y,0,'f',6).arg(z,0,'f',6).arg(deg(LAT,10),deg(LON,10)).toUtf8());
    write(home+"/products/2026/340/WUM0MGXFIN_20263400000_01D_05M_ORB.SP3.gz","x");
    write(home+"/products/sources.conf","SP3 any https://example.org/{file}\n");
    write(home+"/rinex/WGTN00NZL_R_20263400000_01D_30S_MO.rnx",
          QString("%1 %2 %3                  APPROX POSITION XYZ\n").arg(x,14,'f',4).arg(y,14,'f',4).arg(z,14,'f',4).toUtf8());
    //what the window has
    diag::Inputs in;
    in.gui_log<<"        [JGNSS 10:00:00] started (process 1234): gnss_receiver --ntrip-user "+CASTER_USER+":... --gui-port 7790"
              <<QString("        [JGNSS 10:05:00] marked P1: Standalone, 10 positions over 10 s, %1, %2, 48.532 m (NZGD2000 2026.93)").arg(deg(LAT,9),deg(LON,9))
              <<"        [JGNSS 10:06:00] N 5427345.678, E 1748890.123 (NZTM2000)";
    in.hello=QString("{\"type\":\"hello\",\"program\":\"gnss_receiver\",\"protocol\":1,\"input\":\"LC29H\",\"fs\":1,"
                     "\"args\":\"--lc29h /dev/ttyUSB7 --approx %1 --ntrip-user %2:... --gui-port 7790\",\"build\":\"2026-12-08T00:00:00Z\",\"git\":\"abc1234\"}")
             .arg(place,CASTER_USER).toUtf8();
    in.snapshots<<QString("{\"type\":\"snapshot\",\"t\":123.0,\"fix\":{\"ok\":true,\"lat\":%1,\"lon\":%2,\"height\":48.53,\"height_msl\":36.13,"
                          "\"vel_enu\":[0.002,-0.001,0.004],\"hdop\":0.95,\"sigma_enu\":[0.31,0.35,0.82]},"
                          "\"sats\":[{\"id\":\"G07\",\"cn0\":45.1,\"el\":45.0,\"az\":120.5,\"pr\":21456789.123}],"
                          "\"rtk\":{\"mode\":4,\"lat\":%3,\"lon\":%4,\"height\":48.532,\"enu\":[3000.123,4000.456,-80.789],\"baseline\":5001.1,"
                          "\"sigma_enu\":[0.004,0.004,0.010],\"base\":{\"name\":\"AUCK00NZL0\",\"lat\":-36.602844000,\"lon\":174.834386000,\"height\":132.700}}}")
                  .arg(deg(LAT,8),deg(LON,8),deg(LAT,9),deg(LON,9)).toUtf8();
    in.connected_to="127.0.0.1:7790";
    in.known<<QPointF(-41.2851,174.7749);
    in.log_dir=home+"/logs";
    return in;
}

static QStringList all_secrets(bool protect)
{
    QStringList s;
    s<<RTK_USER<<CASTER_USER<<EXTRA_USER<<EXTRA_PASS<<URL_USER<<URL_PASS<<TOKEN<<ENV_PASS<<LOGIN_FILE_SECRET;
    if(protect)s<<RTK_PASS<<CASTER_PASS<<LDS_KEY<<BASEMAPS_KEY;
    else s<<PLAIN_RTK_PASS<<PLAIN_CASTER_PASS<<PLAIN_LDS<<PLAIN_BASEMAPS;
    return s;
}

static void test_report(const QString &home,bool protect)
{
    const char *how=protect?"protected":"plain";
    const diag::Inputs planted=plant(home,protect);
    //(the stored forms: the protected blobs as they're in the settings)
    QStringList stored;
    {
        QSettings st;
        for(const char *k:{"run/rtk_password_protected","run/ntrip_password_protected","map/lds_key_protected","map/basemaps_key_protected"})
            if(st.contains(k))stored<<st.value(k).toString();
        CHECK(protect==(stored.size()==4));
        CHECK(!protect||(!st.contains("run/rtk_password")&&!st.contains("map/lds_key")&&!st.contains("map/basemaps_key")));
    }
    diag::Inputs in=planted;
    QElapsedTimer t;
    t.start();
    in.checks=diag::run_checks(in);
    const qint64 checks_ms=t.restart();
    const diag::Report r=diag::build(in,diag::Options{false});
    const qint64 build_ms=t.elapsed();
    std::printf("%s: the self-test %lld ms, the report %lld ms (%d files, %lld bytes)\n",how,(long long)checks_ms,(long long)build_ms,
                (int)r.files.size(),(long long)r.bytes());
    //(a bound for something pathological, such as scrubbing gone quadratic: it takes 0.4-1.5 s, and a busy
    //machine (8 Dec, this PC with agents' builds) once took over 5)
    CHECK(build_ms<20000);
    QString err;
    const QByteArray zbytes=zipwriter::make(diag::members(r),err);
    CHECK(!zbytes.isEmpty()&&err.isEmpty());
    const Zip z=unzip(zbytes);
    //(every file the report has, and the zip has just those)
    CHECK(z.files.size()==r.files.size());
    for(const char *want:{"README.txt","versions.txt","selftest.txt","settings.txt","gui_log.txt","logs/receiver.log","logs/receiver.old.log",
                          "logs/ppp.log","snapshots.jsonl","state/lc29h/last_fix.txt","state/lc29h/base_position.txt",
                          "state/sdrplay/rtk_known.txt","state/listing.txt","nmea_tail.txt","ppp/RESULT_2026340.json","products.txt",
                          "rinex.txt","devices.txt"})
    {
        if(z.files.contains(want))continue;
        ++failures;
        std::fprintf(stderr,"FAIL %s: no %s in the zip\n",how,want);
    }
    //no secret in any form
    for(const QString &s:all_secrets(protect))absent(z,QString("%1 secret %2").arg(how,s),secret_forms(s));
    for(const QString &s:stored)absent(z,QString("%1 stored blob").arg(how),{s});
    absent(z,"the LINZ login file's name",{"linz_ntrip"});
    absent(z,"the home folder",{home,QDir::toNativeSeparators(home)});
    //(the settings say each one was there, without it)
    const QString settings=QString::fromUtf8(z.files.value("settings.txt"));
    //(a list kept, not a temporary initializer_list chosen by ?:, whose
    //array is gone before the loop reads it)
    const QStringList said=protect?QStringList{"rtk_password_protected = (removed: set)","ntrip_password_protected = (removed: set)",
                                               "lds_key_protected = (removed: set)","basemaps_key_protected = (removed: set)",
                                               "rtk_user = (removed: set)","ntrip_user = (removed: set)","api_token = (removed: set)"}
                                  :QStringList{"rtk_password = (removed: set)","ntrip_password = (removed: set)",
                                               "lds_key = (removed: set)","basemaps_key = (removed: set)","rtk_user = (removed: set)",
                                               "ntrip_user = (removed: set)","api_token = (removed: set)"};
    for(const QString &k:said)
    {
        if(settings.contains(k))continue;
        ++failures;
        std::fprintf(stderr,"FAIL %s: settings.txt hasn't \"%s\"\n",how,qPrintable(k));
    }
    CHECK(settings.contains("geometry = (3 bytes of binary)"));
    //no place finer than about 1 km
    double x=0,y=0,z0=0;
    geodesy::lla_to_ecef(LAT,LON,H,x,y,z0);
    absent(z,QString("%1: the exact place").arg(how),place_forms(x,y,z0));
    //(rounded, and what isn't a place left as it was)
    const QString last_fix=QString::fromUtf8(z.files.value("state/lc29h/last_fix.txt"));
    CHECK(last_fix.contains("position -41.28 174.77 48.532"));
    CHECK(last_fix.contains("time 2447 345678.000")&&last_fix.contains("oscillator_offset_hz 741.1"));
    const QString rlog=QString::fromUtf8(z.files.value("logs/receiver.log"));
    CHECK(rlog.contains("Qt 6.2.4")&&rlog.contains("127.0.0.1:7790")&&rlog.contains("pr 21456789.123"));
    CHECK(rlog.contains("4116.8000000,S,17446.2000000,E"));
    for(const QString &l:rlog.split('\n'))if(l.startsWith('$'))CHECK(checksum_ok(l));
    CHECK(rlog.contains("N 5427000, E 1749000"));
    CHECK(rlog.contains("5 km from the base"));
    CHECK(rlog.contains("--ntrip-user (removed)"));
    CHECK(rlog.contains("ftp://(removed)@mirror.example.net"));
    CHECK(rlog.contains("Authorization: Basic (removed)"));
    CHECK(rlog.contains("~/Documents/gnss_rinex"));
    const QString snaps=QString::fromUtf8(z.files.value("snapshots.jsonl"));
    CHECK(snaps.contains("\"enu\":[3000,4000,0],\"baseline\":5000"));
    CHECK(snaps.contains("\"sigma_enu\":[0.004,0.004,0.010]")&&snaps.contains("\"pr\":21456789.123"));
    CHECK(snaps.contains("\"lat\":-41.28,\"lon\":174.77"));
    const QString ppp=QString::fromUtf8(z.files.value("ppp/RESULT_2026340.json"));
    CHECK(ppp.contains("\"sigma_enu\": [0.004000, 0.005000, 0.010000]")&&ppp.contains("\"deformation_enu\": [0.0123, -0.0456, 0.0011]"));
    CHECK(settings.contains(QString("cx = %1").arg(deg(world_x(LON),2))));
    CHECK(QString::fromUtf8(z.files.value("README.txt")).contains("rounded to about 1 km"));
    //(names only for the RINEX, and a listing, not the products themselves)
    CHECK(QString::fromUtf8(z.files.value("rinex.txt")).contains("WGTN00NZL_R_20263400000_01D_30S_MO.rnx"));
    CHECK(!z.all.contains("APPROX POSITION XYZ"));
    CHECK(QString::fromUtf8(z.files.value("products.txt")).contains("WUM0MGXFIN_20263400000_01D_05M_ORB.SP3.gz"));
    CHECK(!z.all.contains("SP3 any https://example.org"));
    CHECK(QString::fromUtf8(z.files.value("state/listing.txt")).contains("ephemerides.rnx"));
    //(the self-test in it, the LINZ login said set and nothing more)
    const QString st=QString::fromUtf8(z.files.value("selftest.txt"));
    CHECK(st.contains("The LINZ login is set: yes"));

    //with Include exact positions: the place exact, the secrets still out
    const diag::Report re=diag::build(in,diag::Options{true});
    const Zip ze=unzip(zipwriter::make(diag::members(re),err));
    for(const QString &s:all_secrets(protect))absent(ze,QString("%1 secret %2 (exact positions)").arg(how,s),secret_forms(s));
    for(const QString &s:stored)absent(ze,QString("%1 stored blob (exact positions)").arg(how),{s});
    CHECK(ze.files.value("state/lc29h/last_fix.txt").contains(QString("position %1 %2 48.532").arg(deg(LAT,9),deg(LON,9)).toUtf8()));
    CHECK(ze.files.value("state/lc29h/base_position.txt").contains(QString::number(x,'f',4).toUtf8()));
    CHECK(ze.files.value("nmea_tail.txt").contains(nmea_lat(LAT).toUtf8()));
    CHECK(ze.files.value("snapshots.jsonl").contains("\"enu\":[3000.123,4000.456,-80.789]"));
    CHECK(ze.files.value("logs/receiver.log").contains("N 5427345.678, E 1748890.123"));
    CHECK(ze.files.value("README.txt").contains("EXACT"));
    qunsetenv("GNSS_NTRIP_PASSWORD");
}

static void test_zip_writer(const QString &dir)
{
    CHECK(gnss::zip_crc32("123456789",9)==0xCBF43926ul);
    QByteArray big;
    for(int i=0;i<20000;i++)big+="line "+QByteArray::number(i)+" of a log that repeats itself\n";
    QByteArray noise;
    quint32 s=12345;
    for(int i=0;i<4096;i++)
    {
        s=s*1103515245u+12345u;
        noise+=char(s>>24);
    }
    const QVector<zipwriter::Member> m={{"a.txt","hello\n",QDateTime(QDate(2026,12,8),QTime(1,2,4))},
                                        {"logs/big.log",big,QDateTime()},
                                        {"noise.bin",noise,QDateTime()},
                                        {"empty.txt",QByteArray(),QDateTime()},
                                        {QString::fromUtf8("ünïcode/名前.txt"),"x",QDateTime(QDate(1970,1,1),QTime(0,0))}};
    for(const bool deflate:{true,false})
    {
        QString err;
        const QByteArray z=zipwriter::make(m,err,deflate);
        CHECK(!z.isEmpty()&&err.isEmpty());
        gnss::ZipArchive za;
        std::string e;
        CHECK(za.open_memory(std::string(z.constData(),(size_t)z.size()),e));
        CHECK(za.names().size()==(size_t)m.size());
        for(const zipwriter::Member &x:m)
        {
            std::string out;
            CHECK(za.read(x.name.toStdString(),out,e));
            CHECK(QByteArray::fromStdString(out)==x.data);
        }
        if(deflate&&zipwriter::can_deflate())CHECK(z.size()<big.size()/4);
        if(!deflate)CHECK(z.size()>big.size());
    }
    //(names a zip mustn't have, and a name twice)
    for(const QString &bad:{QString("../x"),QString("/abs"),QString("a\\b"),QString("c:/x"),QString("a/../b"),QString(""),QString("d/")})
    {
        QString err;
        CHECK(zipwriter::make({{bad,"x",QDateTime()}},err).isEmpty()&&!err.isEmpty());
    }
    QString err;
    CHECK(zipwriter::make({{"a","1",QDateTime()},{"a","2",QDateTime()}},err).isEmpty()&&err.contains("two files"));
    //(saved whole)
    CHECK(zipwriter::save(dir+"/w.zip",m,err));
    CHECK(QFileInfo(dir+"/w.zip").size()>100);
    CHECK(!zipwriter::save(dir+"/no/such/folder/w.zip",m,err)&&!err.isEmpty());
}

//(a state folder named with a colon, as Linux allows: until 8 Dec the
//whole report failed ("a file's name can't be put in a zip as it is");
//now its files go in with the colon '_', said in README.txt. And members()
//never gives make a name it refuses, nor one twice)
static void test_odd_names(const QString &home)
{
#ifdef Q_OS_UNIX
    const diag::Inputs in=plant(home,false);
    write(home+"/state/odd:name/last_fix.txt","time 2447 345678.000\n");
    const diag::Report r=diag::build(in,diag::Options{false});
    QString err;
    const QByteArray z=zipwriter::make(diag::members(r),err);
    CHECK(!z.isEmpty()&&err.isEmpty());
    if(!err.isEmpty())std::fprintf(stderr,"  the zip: %s\n",qPrintable(err));
    const Zip u=unzip(z);
    CHECK(u.files.value("state/odd_name/last_fix.txt").contains("time 2447 345678.000"));
    CHECK(u.files.contains("state/lc29h/last_fix.txt"));
    CHECK(QString::fromUtf8(u.files.value("README.txt")).contains("\"state/odd:name/last_fix.txt\" can't be a name in a zip"));
    QDir(home+"/state/odd:name").removeRecursively();
#endif
    diag::Report m;
    m.files.push_back({"a:b.txt","1",QDateTime(),"x"});
    m.files.push_back({"a_b.txt","2",QDateTime(),"y"});
    m.files.push_back({"dir\\c.txt","3",QDateTime(),"z"});
    QString e2;
    const Zip u2=unzip(zipwriter::make(diag::members(m),e2));
    CHECK(e2.isEmpty()&&(u2.files.size()==3));
    CHECK((u2.files.value("a_b.txt")=="1")&&(u2.files.value("a_b~2.txt")=="2")&&(u2.files.value("dir_c.txt")=="3"));
    CHECK(zipwriter::clean_name("../x")=="_/x");
    CHECK(zipwriter::name_ok(zipwriter::clean_name("c:\\a\\..\\b"))&&zipwriter::name_ok(zipwriter::clean_name("/")));
    CHECK(!zipwriter::name_ok(QString("a\nb")));
    std::printf("a state folder named with a colon: the report zips, its file under state/odd_name, said in README.txt; "
                "members' names cleaned and made unique\n");
}

static void test_scrubber()
{
    diag::Scrubber sc;
    //(the rules, one by one)
    struct Case {const char *in,*out;};
    const Case cases[]={
        {"position -41.284944213 174.774752252 48.532","position -41.28 174.77 48.532"},
        {"\"lat\":-41.284944213,\"lon\":174.774752252,\"height\":48.532","\"lat\":-41.28,\"lon\":174.77,\"height\":48.532"},
        {"median solution lat=-41.2849442 lon=174.7747523 height=48.5m","median solution lat=-41.28 lon=174.77 height=48.5m"},
        {"lat -41.2849","lat -41.28"},
        {"pin_lat = -41.2849442","pin_lat = -41.28"},
        {"<trkpt lat=\"-41.28494421\" lon=\"174.77475225\">","<trkpt lat=\"-41.28\" lon=\"174.77\">"},
        {"-41.284944°, 174.774752°","-41.28°, 174.77°"},
        {"41.284944 S, 174.774752 E","41.28 S, 174.77 E"},
        {"ECEF -4777967.1234 456789.5678 -4184589.4321","ECEF -4778000 457000 -4185000"},
        {"\"xyz\": [-4777967.123456, 456789.567800, -4184589.432100]","\"xyz\": [-4778000, 457000, -4185000]"},
        {"N 5427345.678, E 1748890.123","N 5427000, E 1749000"},
        {"N 49876.543, E 312345.678 (UTM 31N)","N 50000, E 312000 (UTM 31N)"},
        {"\"used\":{\"G\":9,\"E\":7,\"C\":8,\"J\":1}","\"used\":{\"G\":9,\"E\":7,\"C\":8,\"J\":1}"},
        {"\"enu\":[3000.123,4000.456,-80.789],\"baseline\":5001.1","\"enu\":[3000,4000,0],\"baseline\":5000"},
        {"5.2 km from the base","5 km from the base"},
        {"Lat: -41.284944, Long: 174.774752","Lat: -41.28, Long: 174.77"},
        {"41\xc2\xb0""17.0967'S 174\xc2\xb0""46.4851'E","41.28\xc2\xb0 S 174.77\xc2\xb0 E"},
        {"S41.284944 E174.774752","S41.28 E174.77"},
        //(not places: left as they were)
        {"\"sigma_enu\":[0.004,0.004,0.010],\"vel_enu\":[0.412,1.093,0.004]","\"sigma_enu\":[0.004,0.004,0.010],\"vel_enu\":[0.412,1.093,0.004]"},
        {"Qt 6.2.4 at 127.0.0.1:7790, 2026-12-08 01:02:03","Qt 6.2.4 at 127.0.0.1:7790, 2026-12-08 01:02:03"},
        {"\"pr\":21456789.123,\"L\":-112757654.321,\"cn0\":45.1,\"t\":76836.123","\"pr\":21456789.123,\"L\":-112757654.321,\"cn0\":45.1,\"t\":76836.123"},
        {"G07 L1C E11 B1C x86_64 AUCK00NZL0 TRM57971.00","G07 L1C E11 B1C x86_64 AUCK00NZL0 TRM57971.00"},
        {"post_fail 3.12e-04 ratio 5.1 hdop 0.95","post_fail 3.12e-04 ratio 5.1 hdop 0.95"},
        {"lateral 12.345 longer 12.345","lateral 12.345 longer 12.345"},
    };
    for(const Case &c:cases)
    {
        const QString got=sc.positions(QString::fromUtf8(c.in));
        if(got==QString::fromUtf8(c.out))continue;
        ++failures;
        std::fprintf(stderr,"FAIL scrubber:\n  in   %s\n  got  %s\n  want %s\n",c.in,qPrintable(got),c.out);
    }
    //(NMEA: the minutes rounded to 0.01 degree, the checksum made again)
    const QString gga=sentence(QString("GPGGA,123519.00,%1,S,%2,E,1,08,0.9,48.5,M,12.4,M,,").arg(nmea_lat(LAT),nmea_lon(LON)));
    const QString g=sc.positions(gga);
    CHECK(g.contains(",4116.8000000,S,17446.2000000,E,"));
    CHECK(checksum_ok(g));
    //(degrees, minutes and seconds)
    CHECK(sc.positions(QString::fromUtf8("41°17'5.80\"S")).contains(QString::fromUtf8("41.28° S")));
    //(a place known: any number near it, in any form, even alone)
    diag::Scrubber k;
    k.add_known(LAT,LON,H);
    CHECK(k.positions("lone value -41.2849").contains("-41.28")&&!k.positions("lone value -41.2849").contains("-41.284"));
    CHECK(k.positions("41.284944 by itself").startsWith("41.28 "));
    double x=0,y=0,z=0;
    geodesy::lla_to_ecef(LAT,LON,H,x,y,z);
    CHECK(k.positions(QString("x alone %1").arg(x,0,'f',3))==QString("x alone %1").arg(std::round(x/1000)*1000,0,'f',0));
    CHECK(k.positions(QString("y %1, z %2").arg(y,0,'f',2).arg(z,0,'f',2))==
          QString("y %1, z %2").arg(std::round(y/1000)*1000,0,'f',0).arg(std::round(z/1000)*1000,0,'f',0));
    CHECK(k.positions(QString("cy %1").arg(world_y(LAT),0,'f',6)).contains(QString("cy %1").arg(deg(world_y(LAT),2))));
    CHECK(k.positions(QString("ddmm %1").arg(nmea_lat(LAT)))=="ddmm 4116.8000000");
    //(learnt from a text: a pair with 5 decimals or more)
    diag::Scrubber l;
    l.learn(QString("somewhere %1 %2").arg(deg(LAT,7),deg(LON,7)));
    CHECK(l.known_count()==1);
    CHECK(l.positions("alone 174.77475").contains("alone 174.77")&&!l.positions("alone 174.77475").contains("174.774"));
    //(the secrets: every form, a short one only where it's a login)
    diag::Scrubber s;
    s.add_secret("Sekrit-123");
    s.add_secret("ab");
    s.add_identity("someone@example.org");
    s.add_identity("bob");
    for(const QString &f:secret_forms("Sekrit-123"))CHECK(!s.text("x "+f+" y").contains(f));
    CHECK(s.text("about ab cab").contains("cab"));
    CHECK(s.text("--ntrip-user bob:ab --x").contains("--ntrip-user (removed) --x"));
    CHECK(!s.text("mail someone@example.org").contains("someone"));
    CHECK(s.text("bob's").contains("bob"));
    CHECK(s.text("Proxy-Authorization: Basic Zm9vOmJhcg==").contains("Basic (removed)"));
    CHECK(s.text("GNSS_NTRIP_CASTER_PASSWORD=hunter2").contains("=(removed)"));
    //(positions off: only the secrets)
    s.set_round_positions(false);
    CHECK(s.text("position -41.284944213 174.774752252 Sekrit-123")=="position -41.284944213 174.774752252 (removed)");
}

static void test_checks(const QString &home)
{
    plant(home,true);
    diag::Inputs in;
    in.log_dir=home+"/logs";
    QVector<diag::Check> c=diag::run_checks(in);
    auto find=[&](const QString &id)->diag::Check{for(const diag::Check &x:c)if(x.id==id)return x;return diag::Check();};
    CHECK(find("program").status==diag::Status::Fail);
    CHECK(find("products").status==diag::Status::Ok);
    CHECK(find("disk").status!=diag::Status::NotRun);
    CHECK(find("serial").status==diag::Status::Fail);           //(an LC29H, and no program to list the ports)
    CHECK(find("linz").status==diag::Status::Ok);
    CHECK(find("linz").result.startsWith("yes"));
    CHECK(find("caster").status==diag::Status::NotRun);
    CHECK(find("caster").result.contains("positionz-rt.linz.govt.nz:2101"));
    for(const diag::Check &x:c)
        for(const QString &sec:{RTK_USER,RTK_PASS,CASTER_USER,CASTER_PASS,LDS_KEY,BASEMAPS_KEY})
            CHECK(!x.result.contains(sec)&&!x.detail.contains(sec));
    //(the LINZ login half set: said, and failed while RTK from LINZ is on)
    {
        ReceiverSettings s;
        s.load();
        s.rtk_password.clear();
        s.save();
        c=diag::run_checks(in);
        CHECK(find("linz").status==diag::Status::Fail);
        CHECK(find("linz").result=="no (no password)");
    }
    //(the product folder not there yet: its parent's written to; not
    //writable: failed. Not as root, who can write anywhere)
    {
        QSettings().setValue("ppp/cache_dir",home+"/products_new/inner");
        c=diag::run_checks(in);
        CHECK(find("products").status==diag::Status::Ok);
        CHECK(find("products").result.contains("isn't there yet"));
        CHECK(!QFileInfo(home+"/products_new").exists());
#ifdef Q_OS_UNIX
        if(geteuid()!=0)
        {
            QDir().mkpath(home+"/ro");
            QFile::setPermissions(home+"/ro",QFileDevice::ReadOwner|QFileDevice::ExeOwner);
            QSettings().setValue("ppp/cache_dir",home+"/ro");
            c=diag::run_checks(in);
            CHECK(find("products").status==diag::Status::Fail);
            QFile::setPermissions(home+"/ro",QFileDevice::ReadOwner|QFileDevice::WriteOwner|QFileDevice::ExeOwner);
        }
#endif
    }
    //(the hook: a check added by another feature runs after the rest)
    diag::add_check([](const diag::Inputs &)
    {
        return diag::Check{"antenna","The antenna is powered",diag::Status::Info,"not known yet (RF health)",QString()};
    });
    c=diag::run_checks(in);
    CHECK(!c.isEmpty()&&(c.last().id=="antenna"));
}

static void test_dialog(const QString &home)
{
    const diag::Inputs in=plant(home,true);
    DiagnosticDialog d(in);
    d.show();
    QApplication::processEvents();
    //(the default is the constant's: one line decides it)
    CHECK(d.exact_positions()==diag::exact_positions_default);
    QCheckBox *box=d.findChild<QCheckBox*>("diag_exact");
    CHECK(box&&(box->isChecked()==diag::exact_positions_default));
    CHECK(box&&box->text()=="Include exact positions (for a precise-positioning problem)");
    //(the list is the zip's files, before anything's saved)
    QTreeWidget *files=d.findChild<QTreeWidget*>("diag_files");
    CHECK(files&&(files->topLevelItemCount()==d.report().files.size())&&(files->topLevelItemCount()>=15));
    //(nothing went to the network, and nothing could have: the caster's
    //test isn't even made until Test is pressed)
    CHECK(d.findChildren<QTcpSocket*>().isEmpty());
    CHECK(d.findChildren<NtripLoginTest*>().isEmpty());
    CHECK(d.findChild<QPushButton*>("diag_test_caster")!=nullptr);
    bool untested=false;
    for(const diag::Check &c:d.checks())untested|=(c.id=="caster")&&(c.status==diag::Status::NotRun);
    CHECK(untested);
    //(rounded; ticked, exact; each file shown as it'll be saved)
    auto file=[&](const QString &name){for(const diag::File &f:d.report().files)if(f.name==name)return f.data;return QByteArray();};
    CHECK(!file("state/lc29h/last_fix.txt").contains(deg(LAT,9).toUtf8()));
    d.set_exact_positions(true);
    CHECK(file("state/lc29h/last_fix.txt").contains(deg(LAT,9).toUtf8()));
    d.choose("state/lc29h/last_fix.txt");
    QApplication::processEvents();
    QPlainTextEdit *pv=d.findChild<QPlainTextEdit*>("diag_preview");
    CHECK(pv&&pv->toPlainText().contains(deg(LAT,9)));
    d.set_exact_positions(false);
    QApplication::processEvents();
    CHECK(pv&&!pv->toPlainText().contains(deg(LAT,9))&&pv->toPlainText().contains("-41.28 174.77"));
    //(saved: the zip is what was listed)
    QString err;
    CHECK(d.save_to(home+"/saved.zip",err));
    QFile f(home+"/saved.zip");
    CHECK(f.open(QIODevice::ReadOnly));
    const Zip z=unzip(f.readAll());
    CHECK(z.files.size()==d.report().files.size());
    for(const QString &s:all_secrets(true))absent(z,"the saved zip's "+s,secret_forms(s));
    d.close();
}

int main(int argc,char *argv[])
{
    //(the GUI's folders and settings in a folder of the test's own, never
    //the user's)
    QTemporaryDir dir;
    if(!dir.isValid())
    {
        std::fprintf(stderr,"no temporary folder\n");
        return 1;
    }
    const QString home=QDir(dir.path()).filePath("home");
    QDir().mkpath(home);
    for(const char *v:{"HOME","XDG_CONFIG_HOME","XDG_DATA_HOME","XDG_CACHE_HOME"})qputenv(v,home.toLocal8Bit());
    if(qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))qputenv("QT_QPA_PLATFORM","offscreen");
    QApplication app(argc,argv);
    QStandardPaths::setTestModeEnabled(true);
    QCoreApplication::setOrganizationName("gnss_receiver_tests");
    QCoreApplication::setApplicationName("gnss_gui_diag_tests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
    test_zip_writer(dir.path());
    test_scrubber();
    test_report(home,true);
    test_report(home,false);
    test_odd_names(home);
    test_checks(home);
    test_dialog(home);
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_diag_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_diag_tests: all passed\n");
    return 0;
}
