#include "diagreport.h"
#include "build_info.h"
#include "geodesy.h"
#include "pppjob.h"
#include "receiversettings.h"

#include <QCoreApplication>
#include <QDir>
#include <QDirIterator>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QGuiApplication>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMap>
#include <QProcess>
#include <QRegularExpression>
#include <QSet>
#include <QSettings>
#include <QStandardPaths>
#include <QStorageInfo>
#include <QSysInfo>
#include <QTemporaryFile>
#include <QThread>
#include <QUrl>

#include <algorithm>
#include <cstring>

#if (defined(__x86_64__)||defined(__i386__))&&(defined(__GNUC__)||defined(__clang__))
#include <cpuid.h>
#define DIAG_X86 1
#endif

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace diag {

QString status_word(Status s)
{
    switch(s)
    {
    case Status::Ok:return "ok";
    case Status::Warn:return "warning";
    case Status::Fail:return "FAILED";
    case Status::Info:return "-";
    case Status::NotRun:return "not run";
    }
    return QString();
}

qint64 Report::bytes() const
{
    qint64 n=0;
    for(const File &f:files)n+=f.data.size();
    return n;
}

QVector<zipwriter::Member> members(const Report &r)
{
    //(every name one a zip takes, and once: a file the report holds never
    //fails the whole zip (build makes them so and says it; this is for any
    //report made otherwise))
    QVector<zipwriter::Member> m;
    QSet<QString> seen;
    for(const File &f:r.files)
    {
        QString n=zipwriter::name_ok(f.name)?f.name:zipwriter::clean_name(f.name);
        if(seen.contains(n))
        {
            const QFileInfo fi(n);
            const QString dir=(fi.path()==".")?QString():fi.path()+"/";
            const QString suffix=fi.completeSuffix().isEmpty()?QString():"."+fi.completeSuffix();
            for(int k=2;seen.contains(n);k++)n=dir+fi.baseName()+QString("~%1").arg(k)+suffix;
        }
        seen.insert(n);
        m.push_back({n,f.data,f.modified});
    }
    return m;
}

QString default_file_name()
{
    //(its time UTC, as the report's own times are; until 9 Dec 2026 local)
    return "gnss_diagnostic_"+QDateTime::currentDateTimeUtc().toString("yyyyMMdd-HHmm")+".zip";
}

bool is_secret_key(const QString &key)
{
    const QString k=key.section('/',-1).toLower();
    //(the ones there are now, named: the caster's and the corrections'
    //passwords, the LDS key and LINZ Basemaps' key, plain or protected)
    static const QStringList named={"ntrip_password","ntrip_password_protected","rtk_password","rtk_password_protected",
                                    "lds_key","lds_key_protected","basemaps_key","basemaps_key_protected"};
    if(named.contains(k)||k.endsWith("_protected"))return true;
    //(and any key added later that says it's one)
    for(const char *w:{"password","passwd","secret","token","credential","login","apikey","api_key"})
        if(k.contains(QLatin1String(w)))return true;
    return k.endsWith("_key")||(k=="key");
}

bool is_identity_key(const QString &key)
{
    const QString k=key.section('/',-1).toLower();
    return k.endsWith("_user")||(k=="user")||(k=="username")||(k=="user_name");
}

//=============================================================== the scrubber

namespace {

//(a number in a line: where, its value, its decimals)
struct Tok
{
    int start=0,end=0;
    double v=0;
    int dec=0;
    bool plus=false;
};

//(numbers that stand alone: not part of a name (G07, L1C, x86_64), a
//version or an address (6.2.4, 127.0.0.1); a sign is one only after
//something that isn't a word's or a number's (2026-12-08 is three numbers))
QVector<Tok> toks(const QString &line)
{
    static const QRegularExpression re("(?<![A-Za-z0-9_.])[-+]?\\d+(?:\\.\\d+)?(?![0-9]|\\.\\d)");
    QVector<Tok> v;
    QRegularExpressionMatchIterator it=re.globalMatch(line);
    while(it.hasNext())
    {
        const QRegularExpressionMatch m=it.next();
        Tok k;
        k.start=(int)m.capturedStart();
        k.end=(int)m.capturedEnd();
        const QString s=m.captured();
        k.plus=s.startsWith('+');
        k.v=(k.plus?s.mid(1):s).toDouble();
        const int dot=(int)s.indexOf('.');
        k.dec=(dot<0)?0:(int)(s.size()-dot-1);
        v.push_back(k);
    }
    return v;
}

//(what's between two numbers that belong together: a few characters, no digit)
bool short_gap(const QString &g,int most)
{
    if(g.size()>most)return false;
    for(const QChar c:g)if(c.isDigit())return false;
    return true;
}

//(what's between a latitude and a longitude as they're written: spaces,
//commas, quotes, brackets, = and :, a degree sign, the hemisphere's letter,
//the words lat and lon. Not "rms_phase": two numbers with other words
//between them aren't a place)
bool coordinate_gap(const QString &g)
{
    if(!short_gap(g,24))return false;
    static const QRegularExpression re("^[\\s,;:=/|()\\[\\]{}\"'\\x{00B0}]*"
                                       "(?:(?:(?i:latitude|longitude|lat|long|lon|lng|&deg;|deg)|[NSEW])[\\s,;:=/|()\\[\\]{}\"'\\x{00B0}]*){0,3}$");
    return re.match(g).hasMatch();
}

bool near_sorted(const QVector<double> &sorted,double x,double tol)
{
    const auto it=std::lower_bound(sorted.begin(),sorted.end(),x-tol);
    return (it!=sorted.end())&&(*it<=x+tol);
}

//(a number written as rounded: degrees to 0.01, metres to 1000, km to 1)
QString written(double v,int dec,bool plus)
{
    if(v==0)v=0;//(no "-0.00")
    QString s=QString::number(v,'f',dec);
    if(s.startsWith('-')&&(s.mid(1).toDouble()==0))s=s.mid(1);
    if(plus&&!s.startsWith('-'))s.prepend('+');
    return s;
}

//(NMEA's ddmm.mmmm (dddmm.mmmm) of DEG, rounded to 0.01 degree, as many
//decimals of minutes as it had)
QString ddmm(double deg,int deg_digits,int dec)
{
    const double r=Scrubber::round_degrees(std::fabs(deg));
    const double d=std::floor(r+1e-9);
    double m=(r-d)*60.0;
    if(m<0)m=0;
    return QString("%1%2").arg((int)d,deg_digits,10,QChar('0')).arg(m,3+dec-(dec?0:1),'f',dec,QChar('0'));
}

//(an NMEA sentence's checksum made again: the XOR of what's between $ and *)
QString checksums(const QString &line)
{
    static const QRegularExpression re("\\$([^$*\\r\\n]*)\\*([0-9A-Fa-f]{2})");
    QString out;
    int at=0;
    QRegularExpressionMatchIterator it=re.globalMatch(line);
    while(it.hasNext())
    {
        const QRegularExpressionMatch m=it.next();
        out+=line.mid(at,m.capturedStart(2)-at);
        unsigned x=0;
        for(const QChar c:m.captured(1))x^=(unsigned)(c.unicode()&0xff);
        out+=QString("%1").arg(x,2,16,QChar('0')).toUpper();
        at=(int)m.capturedEnd(2);
    }
    out+=line.mid(at);
    return out;
}

enum How {Keep=0,Deg,Metres,Km,Nmea};

}

void Scrubber::add_secret(const QString &value)
{
    if(value.size()<3)return;
    secret_forms_<<forms(value);
    secret_forms_.removeDuplicates();
    std::sort(secret_forms_.begin(),secret_forms_.end(),[](const QString &a,const QString &b){return a.size()>b.size();});
}

void Scrubber::add_identity(const QString &value)
{
    if(value.trimmed().size()<6)return;
    identity_forms_<<forms(value.trimmed());
    identity_forms_.removeDuplicates();
    std::sort(identity_forms_.begin(),identity_forms_.end(),[](const QString &a,const QString &b){return a.size()>b.size();});
}

QStringList Scrubber::forms(const QString &secret)
{
    QStringList f;
    if(secret.isEmpty())return f;
    const QByteArray u=secret.toUtf8();
    f<<secret;
    //(base64, whole and URL-safe; and inside a longer base64 text, a Basic
    //Authorization's "user:password", the characters only it decides at each
    //of the three places it can start in a 3-byte group)
    f<<QString::fromLatin1(u.toBase64())<<QString::fromLatin1(u.toBase64(QByteArray::Base64UrlEncoding|QByteArray::OmitTrailingEquals));
    for(int k=0;k<3;k++)
    {
        const QByteArray padded=QByteArray(k,'\0')+u;
        const int total=(int)padded.size();
        const int from=(8*k+5)/6,to=(8*total)/6;
        if(to-from<4)continue;
        f<<QString::fromLatin1(padded.toBase64(QByteArray::OmitTrailingEquals).mid(from,to-from));
        f<<QString::fromLatin1(padded.toBase64(QByteArray::Base64UrlEncoding|QByteArray::OmitTrailingEquals).mid(from,to-from));
    }
    //(hex, both cases; percent-encoded; JSON-escaped)
    f<<QString::fromLatin1(u.toHex())<<QString::fromLatin1(u.toHex()).toUpper();
    f<<QString::fromLatin1(QUrl::toPercentEncoding(secret));
    QString j=secret;
    j.replace("\\","\\\\").replace("\"","\\\"");
    f<<j;
    f.removeDuplicates();
    f.removeAll(QString());
    std::sort(f.begin(),f.end(),[](const QString &a,const QString &b){return a.size()>b.size();});
    return f;
}

void Scrubber::set_home(const QString &home)
{
    homes_.clear();
    const QString h=QDir::cleanPath(home);
    //(not a root, which would take every path's start)
    if((h.size()<4)||(h=="/")||QDir(h).isRoot())return;
    QString j=QDir::toNativeSeparators(h);
    j.replace("\\","\\\\");
    homes_<<h<<QDir::toNativeSeparators(h)<<j;
    homes_.removeDuplicates();
    std::sort(homes_.begin(),homes_.end(),[](const QString &a,const QString &b){return a.size()>b.size();});
}

void Scrubber::keep(double lat,double lon,double h)
{
    if(!std::isfinite(lat)||!std::isfinite(lon)||(std::fabs(lat)>90)||(std::fabs(lon)>180))return;
    //(nowhere: zeros mean not known)
    if((std::fabs(lat)<1e-6)&&(std::fabs(lon)<1e-6))return;
    //(once to 0.01 degree: the sweep looks 0.05 degree around each; and a
    //drive's thousands of fixes stop somewhere)
    const qint64 cell=(qint64)(std::lround(lat*100)+9000)*40000+(std::lround(lon*100)+18000);
    if(cells_.contains(cell)||(known_.size()>=20000))return;
    cells_.insert(cell);
    known_.push_back({lat,lon,h});
    dirty_=true;
}

void Scrubber::add_known(double lat,double lon,double h)
{
    keep(lat,lon,h);
}

void Scrubber::index() const
{
    dirty_=false;
    deg_.clear();
    ecef_.clear();
    world_.clear();
    for(const Known &k:known_)
    {
        deg_<<std::fabs(k.lat)<<std::fabs(k.lon);
        double x=0,y=0,z=0;
        geodesy::lla_to_ecef(k.lat,k.lon,std::isfinite(k.h)?k.h:0.0,x,y,z);
        for(const double c:{x,y,z})if(std::fabs(c)>=1e5)ecef_<<std::fabs(c);
        //(the map's centre, world pixels at zoom 0: track.cpp's world_x and world_y)
        world_<<(k.lon+180.0)/360.0*256.0;
        const double s=std::sin(qBound(-85.05,k.lat,85.05)*M_PI/180.0);
        world_<<(0.5-std::log((1+s)/(1-s))/(4*M_PI))*256.0;
    }
    for(QVector<double> *v:{&deg_,&ecef_,&world_})std::sort(v->begin(),v->end());
}

void Scrubber::learn(const QString &text)
{
    for(const QString &line0:text.split('\n'))
    {
        //(NMEA's places)
        static const QRegularExpression nm(",(\\d{2})(\\d{2}\\.\\d+),([NS]),(\\d{3})(\\d{2}\\.\\d+),([EW])");
        QRegularExpressionMatchIterator ni=nm.globalMatch(line0);
        while(ni.hasNext())
        {
            const QRegularExpressionMatch m=ni.next();
            double lat=m.captured(1).toInt()+m.captured(2).toDouble()/60.0;
            double lon=m.captured(4).toInt()+m.captured(5).toDouble()/60.0;
            if(m.captured(3)=="S")lat=-lat;
            if(m.captured(6)=="W")lon=-lon;
            keep(lat,lon,qQNaN());
        }
        const QVector<Tok> t=toks(line0);
        for(int i=0;i+1<t.size();i++)
        {
            const QString gap=line0.mid(t[i].end,t[i+1].start-t[i].end);
            //(ECEF on the Earth's surface)
            if((i+2<t.size())&&short_gap(gap,16)&&short_gap(line0.mid(t[i+1].end,t[i+2].start-t[i+1].end),16))
            {
                const double x=t[i].v,y=t[i+1].v,z=t[i+2].v;
                const double r=std::sqrt(x*x+y*y+z*z);
                if((r>6.2e6)&&(r<6.6e6))
                {
                    double lat=0,lon=0,h=0;
                    geodesy::ecef_to_lla(x,y,z,lat,lon,h);
                    keep(lat,lon,h);
                    continue;
                }
            }
            //(a latitude and longitude, 5 decimals or more: a metre or better)
            if((t[i].dec<5)||(t[i+1].dec<5)||!coordinate_gap(gap))continue;
            const double a=t[i].v,b=t[i+1].v;
            if((std::fabs(a)<=90)&&(std::fabs(b)<=180)&&(std::max(std::fabs(a),std::fabs(b))>=1))keep(a,b,qQNaN());
            else if((std::fabs(b)<=90)&&(std::fabs(a)<=180)&&(std::max(std::fabs(a),std::fabs(b))>=1))keep(b,a,qQNaN());
        }
    }
}

QString Scrubber::secrets(QString s) const
{
    for(const QString &f:secret_forms_)s.replace(f,"(removed)");
    for(const QString &f:identity_forms_)s.replace(f,"(removed)");
    //(where a login is, whatever its length: --ntrip-user USER[:PASSWORD], a
    //URL's user and password, an Authorization header, the receiver's
    //password variables)
    static const QRegularExpression ntrip_user("(--ntrip-user(?:=|\\s+))(?:\"[^\"]*\"|'[^']*'|[^\\s\"']+)");
    static const QRegularExpression url_user("([A-Za-z][A-Za-z0-9+.-]*://)[^/@\\s\"'<>]+@");
    static const QRegularExpression auth("((?:proxy-)?authorization\\s*:\\s*[A-Za-z]+\\s+)[^\\s\"'<>]+",
                                         QRegularExpression::CaseInsensitiveOption);
    static const QRegularExpression env("((?:GNSS_NTRIP_CASTER_PASSWORD|GNSS_NTRIP_PASSWORD|GNSS_NTRIP_USER)\\s*[=:]\\s*)[^\\s\"']+");
    s.replace(ntrip_user,"\\1(removed)");
    s.replace(url_user,"\\1(removed)@");
    s.replace(auth,"\\1(removed)");
    s.replace(env,"\\1(removed)");
    return s;
}

QString Scrubber::text(const QString &s0) const
{
    QString s=secrets(s0);
    for(const QString &h:homes_)
    {
#ifdef Q_OS_WIN
        const QRegularExpression re(QRegularExpression::escape(h)+"(?![A-Za-z0-9_.-])",QRegularExpression::CaseInsensitiveOption);
#else
        const QRegularExpression re(QRegularExpression::escape(h)+"(?![A-Za-z0-9_.-])");
#endif
        s.replace(re,"~");
    }
    if(!round_)return s;
    QStringList lines=s.split('\n');
    for(QString &l:lines)l=positions(l);
    return lines.join('\n');
}

QByteArray Scrubber::bytes(const QByteArray &utf8) const
{
    return text(QString::fromUtf8(utf8)).toUtf8();
}

QString Scrubber::nmea(const QString &line) const
{
    //(a place in a sentence: ,ddmm.mmmm,N,dddmm.mmmm,E)
    static const QRegularExpression re(",(\\d{2})(\\d{2}\\.\\d+),([NS]),(\\d{3})(\\d{2}\\.\\d+),([EW])");
    if(!line.contains(','))return line;
    QString out;
    int at=0;
    bool changed=false;
    QRegularExpressionMatchIterator it=re.globalMatch(line);
    while(it.hasNext())
    {
        const QRegularExpressionMatch m=it.next();
        out+=line.mid(at,m.capturedStart()-at);
        at=(int)m.capturedEnd();
        const double lat=m.captured(1).toInt()+m.captured(2).toDouble()/60.0;
        const double lon=m.captured(4).toInt()+m.captured(5).toDouble()/60.0;
        out+=","+ddmm(lat,2,(int)m.captured(2).size()-3)+","+m.captured(3)+","+ddmm(lon,3,(int)m.captured(5).size()-3)+","+m.captured(6);
        changed=true;
    }
    if(!changed)return line;
    out+=line.mid(at);
    return checksums(out);
}

QString Scrubber::dms(const QString &line0) const
{
    //(degrees written other ways: 36°50'54.6"S (degrees, minutes and
    //seconds), 36°50.910'S (and decimal minutes), S36.84850 (the hemisphere
    //first): each as decimal degrees, rounded)
    static const QRegularExpression dms_re("(\\d{1,3})\\s*\\x{00B0}\\s*(\\d{1,2})\\s*['\\x{2032}]\\s*(\\d{1,2}(?:\\.\\d+)?)\\s*(?:''|\"|\\x{2033})?\\s*([NSEW]?)");
    static const QRegularExpression dm_re("(\\d{1,3})\\s*\\x{00B0}\\s*(\\d{1,2}\\.\\d+)\\s*['\\x{2032}]\\s*([NSEW]?)");
    static const QRegularExpression hemi_re("(?<![A-Za-z0-9_.])([NSEW])\\s?(\\d{1,3}\\.\\d{3,})(?![0-9])");
    auto each=[](const QString &line,const QRegularExpression &re,const std::function<QString(const QRegularExpressionMatch &)> &f)
    {
        QString out;
        int at=0;
        QRegularExpressionMatchIterator it=re.globalMatch(line);
        while(it.hasNext())
        {
            const QRegularExpressionMatch m=it.next();
            out+=line.mid(at,m.capturedStart()-at);
            at=(int)m.capturedEnd();
            out+=f(m);
        }
        out+=line.mid(at);
        return out;
    };
    QString line=line0;
    if(line.contains(QChar(0x00B0)))
    {
        line=each(line,dms_re,[](const QRegularExpressionMatch &m)
        {
            const double d=m.captured(1).toInt()+m.captured(2).toInt()/60.0+m.captured(3).toDouble()/3600.0;
            return QString::number(round_degrees(d),'f',2)+QChar(0x00B0)+(m.captured(4).isEmpty()?QString():" "+m.captured(4));
        });
        line=each(line,dm_re,[](const QRegularExpressionMatch &m)
        {
            const double d=m.captured(1).toInt()+m.captured(2).toDouble()/60.0;
            return QString::number(round_degrees(d),'f',2)+QChar(0x00B0)+(m.captured(3).isEmpty()?QString():" "+m.captured(3));
        });
    }
    return each(line,hemi_re,[](const QRegularExpressionMatch &m)
    {
        const double d=m.captured(2).toDouble();
        return (d<=180)?m.captured(1)+QString::number(round_degrees(d),'f',2):m.captured(0);
    });
}

QString Scrubber::positions(const QString &line0) const
{
    const QString line=dms(nmea(line0));
    const QVector<Tok> t=toks(line);
    const int n=(int)t.size();
    if(!n)return line;
    QVector<int> how(n,Keep);
    auto between=[&](int i){return line.mid(t[i].end,t[i+1].start-t[i].end);};
    auto before=[&](int i){const int a=i?t[i-1].end:0;return line.mid(a,t[i].start-a);};
    auto after=[&](int i){const int b=(i+1<n)?t[i+1].start:(int)line.size();return line.mid(t[i].end,b-t[i].end);};
    //(ECEF: three numbers together whose length is the Earth's radius)
    for(int i=0;i+2<n;i++)
    {
        if(!short_gap(between(i),16)||!short_gap(between(i+1),16))continue;
        const double x=t[i].v,y=t[i+1].v,z=t[i+2].v;
        const double r=std::sqrt(x*x+y*y+z*z);
        if((r>6.2e6)&&(r<6.6e6))how[i]=how[i+1]=how[i+2]=Metres;
    }
    //(RTK's line from the base, which with the base's place is the
    //antenna's: the snapshot's "enu":[e,n,u] and "baseline":d, and a
    //distance in km)
    static const QRegularExpression enu_re("\"enu\"\\s*:\\s*\\[\\s*$");
    static const QRegularExpression baseline_re("\"baseline\"\\s*:\\s*$");
    static const QRegularExpression km_re("^\\s*km\\b");
    for(int i=0;i<n;i++)
    {
        if(how[i])continue;
        if(enu_re.match(before(i)).hasMatch())
        {
            how[i]=Metres;
            for(int k=i+1;(k<n)&&(k<i+3)&&short_gap(between(k-1),4);k++)how[k]=Metres;
        }
        else if(baseline_re.match(before(i)).hasMatch())how[i]=Metres;
        else if((t[i].dec>=1)&&km_re.match(after(i)).hasMatch())how[i]=Km;
    }
    //(a grid's east and north, NZTM2000's: "N 5920345.678, E 1757123.456",
    //easting and northing, or a pair of large numbers with cm)
    static const QRegularExpression grid_re("(?:^|[^A-Za-z])(?:E|N|(?i:east|north|easting|northing))[\"']?\\s*[:=]?\\s*[\"']?\\s*$");
    for(int i=0;i<n;i++)
    {
        const double a=std::fabs(t[i].v);
        if(how[i]||(a<1e4)||(a>=1e7)||(t[i].dec<1))continue;
        //(named: from 10 km, UTM's northings near the equator too)
        if(grid_re.match(before(i)).hasMatch())
        {
            how[i]=Metres;
            continue;
        }
        if((a>=1e5)&&(i+1<n)&&(t[i].dec>=2)&&(t[i+1].dec>=2)&&short_gap(between(i),6))
        {
            const double b=std::fabs(t[i+1].v);
            if((b>=1e5)&&(b<1e7))how[i]=how[i+1]=Metres;
        }
    }
    //(a latitude or longitude by its name: lat -36.84850, "lon":174.762, lat="...")
    static const QRegularExpression deg_re("(?:^|[^A-Za-z])(?:lat|lon|long|lng|latitude|longitude)[\"']?\\s*[:=]?\\s*[\"']?\\s*$",
                                           QRegularExpression::CaseInsensitiveOption);
    for(int i=0;i<n;i++)
        if(!how[i]&&(t[i].dec>=3)&&(std::fabs(t[i].v)<=180)&&deg_re.match(before(i)).hasMatch())how[i]=Deg;
    //(a latitude and longitude together: two numbers, one a latitude and the
    //other a longitude, with only what's written between coordinates
    //between them. Those with 5 decimals or more first (a metre or better,
    //as positions are written), one of them 1 or more; then, with 3 or more,
    //both 1 or more (not a velocity's [0.412,1.093]), a pair neither of whose
    //numbers is in one already: so the height after "lat lon" isn't taken
    //for a longitude's partner)
    QVector<bool> paired(n,false);
    for(const int least:{5,3})
        for(int i=0;i+1<n;i++)
        {
            if((t[i].dec<least)||(t[i+1].dec<least)||paired[i]||paired[i+1]||!coordinate_gap(between(i)))continue;
            const double a=std::fabs(t[i].v),b=std::fabs(t[i+1].v);
            if(!(((a<=90)&&(b<=180))||((a<=180)&&(b<=90))))continue;
            if(((least==5)&&(std::max(a,b)<1))||((least==3)&&(std::min(a,b)<1)))continue;
            paired[i]=paired[i+1]=true;
            if(!how[i])how[i]=Deg;
            if(!how[i+1])how[i+1]=Deg;
        }
    //(and any number near a place known to be the user's, whatever's
    //around it: its degrees, its ECEF, its map centre, its NMEA)
    if(dirty_)index();
    for(int i=0;i<n;i++)
    {
        if(how[i])continue;
        const double a=std::fabs(t[i].v);
        if((t[i].dec>=3)&&(a<=180)&&near_sorted(deg_,a,0.05))how[i]=Deg;
        else if((a>=1e5)&&(a<7e6)&&near_sorted(ecef_,a,10000))how[i]=Metres;
        else if((t[i].dec>=3)&&(t[i].v>=0)&&(t[i].v<=256)&&near_sorted(world_,t[i].v,0.05))how[i]=Deg;
        else if((t[i].dec>=2)&&(a>=100)&&(a<18100))
        {
            const double d=std::floor(a/100),m=a-100*d;
            if((m<60)&&near_sorted(deg_,d+m/60,0.05))how[i]=Nmea;
        }
    }
    QString out;
    int at=0;
    for(int i=0;i<n;i++)
    {
        out+=line.mid(at,t[i].start-at);
        at=t[i].end;
        const Tok &k=t[i];
        switch(how[i])
        {
        case Deg:out+=written(round_degrees(k.v),2,k.plus);break;
        case Metres:out+=written(round_metres(k.v),0,k.plus);break;
        case Km:out+=written(std::round(k.v),0,k.plus);break;
        case Nmea:
        {
            const int whole=(int)QString::number(std::floor(std::fabs(k.v)),'f',0).size();
            out+=(k.v<0?QString("-"):QString())+ddmm(std::floor(std::fabs(k.v)/100)+(std::fabs(k.v)-100*std::floor(std::fabs(k.v)/100))/60,
                                                    qMax(1,whole-2),k.dec);
            break;
        }
        default:out+=line.mid(k.start,k.end-k.start);
        }
    }
    out+=line.mid(at);
    return out;
}

//=============================================================== gathering

namespace {

const qint64 log_head=128*1024,log_tail=1024*1024;

QString when(const QDateTime &t)
{
    return t.isValid()?t.toUTC().toString("yyyy-MM-dd HH:mm:ss 'UTC'"):QString("?");
}

//(a build's ISO time, "2026-12-08T19:30:10Z", as the report's other times:
//"2026-12-08 19:30:10 UTC"; one that isn't a time as it is)
QString build_when(const QString &iso)
{
    const QDateTime t=QDateTime::fromString(iso,Qt::ISODate);
    return t.isValid()?when(t):iso;
}

//(a program's --version first line, "gnss_receiver 2026-12-08T19:30:10Z
//abc1234", with its time as the report's: "gnss_receiver, built 2026-12-08
//19:30:10 UTC, git abc1234"; another as it is)
QString version_line(const QString &v)
{
    const QStringList w=v.split(' ');
    if((w.size()!=3)||!QDateTime::fromString(w[1],Qt::ISODate).isValid())return v;
    return QString("%1, built %2, git %3").arg(w[0],build_when(w[1]),w[2]);
}

QString human(qint64 n)
{
    if(n<1024)return QString("%1 bytes").arg(n);
    if(n<1024*1024)return QString("%1 kB").arg(n/1024.0,0,'f',1);
    if(n<1024ll*1024*1024)return QString("%1 MB").arg(n/1048576.0,0,'f',1);
    return QString("%1 GB").arg(n/1073741824.0,0,'f',1);
}

//(the files the report never reads or names: logins)
bool private_name(const QString &name)
{
    const QString n=name.toLower();
    for(const char *w:{"linz_ntrip","login","netrc","password","passwd","secret","credential","token"})
        if(n.contains(QLatin1String(w)))return true;
    return false;
}

//(a file, or its first HEAD and last TAIL bytes in whole lines when it's longer)
QByteArray read_capped(const QString &path,qint64 head,qint64 tail)
{
    QFile f(path);
    if(!f.open(QIODevice::ReadOnly))return QByteArray();
    const qint64 n=f.size();
    if(n<=head+tail)return f.readAll();
    QByteArray a=f.read(head);
    const int nl=(int)a.lastIndexOf('\n');
    if(nl>0)a.truncate(nl+1);
    f.seek(n-tail);
    QByteArray b=f.readAll();
    const int first=(int)b.indexOf('\n');
    if(first>=0)b.remove(0,first+1);
    return a+QString("\n... (%1 left out: its start and end are here) ...\n\n").arg(human(n-a.size()-b.size())).toUtf8()+b;
}

//(a file's last lines, at most N and BYTES)
QByteArray tail_lines(const QString &path,int n,qint64 bytes)
{
    QFile f(path);
    if(!f.open(QIODevice::ReadOnly))return QByteArray();
    if(f.size()>bytes)f.seek(f.size()-bytes);
    QList<QByteArray> lines=f.readAll().split('\n');
    if(f.size()>bytes&&!lines.isEmpty())lines.removeFirst();
    while(lines.size()>n)lines.removeFirst();
    return lines.join('\n');
}

//(a folder's files, its folders' too: SIZES, each one's size and time; at
//most MOST of them, said if there are more)
QString listing(const QString &dir,bool sizes,int most,bool below=true)
{
    if(dir.isEmpty()||!QFileInfo(dir).isDir())return QString("(%1: no such folder)\n").arg(dir.isEmpty()?QString("not set"):dir);
    QStringList lines;
    int n=0;
    qint64 total=0;
    QDirIterator it(dir,QDir::Files|QDir::Hidden|QDir::System|QDir::NoDotAndDotDot,
                    below?QDirIterator::Subdirectories:QDirIterator::NoIteratorFlags);
    while(it.hasNext())
    {
        const QString p=it.next();
        const QFileInfo fi=it.fileInfo();
        const QString rel=QDir(dir).relativeFilePath(p);
        bool hidden=false;
        for(const QString &part:rel.split('/'))hidden|=private_name(part);
        if(hidden)continue;
        n++;
        total+=fi.size();
        if(lines.size()<most)
            lines<<(sizes?QString("%1  %2  %3").arg(fi.size(),12).arg(when(fi.lastModified()),rel):rel);
    }
    lines.sort();
    QString t=dir+(sizes?QString(": %1 files, %2\n").arg(n).arg(human(total)):QString(": %1 files\n").arg(n));
    for(const QString &l:lines)t+="  "+l+"\n";
    if(n>lines.size())t+=QString("  ... and %1 more\n").arg(n-lines.size());
    return t;
}

//(a program's output, asked once in a while: the report and the self-test
//both ask the receiver for its --version and --list-serial)
QString program_output(const QString &program,const QStringList &args,int ms)
{
    struct Answer {qint64 at;QString text;};
    static QHash<QString,Answer> asked;
    const QString key=program+"\n"+args.join('\n');
    const qint64 now=QDateTime::currentMSecsSinceEpoch();
    const auto it=asked.constFind(key);
    if((it!=asked.constEnd())&&(now-it->at<15000))return it->text;
    QString out;
    if(!program.isEmpty())
    {
        QProcess p;
        p.start(program,args);
        if(p.waitForStarted(2000))
        {
            if(!p.waitForFinished(ms))
            {
                p.kill();
                p.waitForFinished(1000);
            }
            out=QString::fromUtf8(p.readAllStandardOutput());
        }
    }
    asked.insert(key,{now,out});
    return out;
}

//("LAT,LON[,H]" as typed in Settings: a place, or false)
bool parse_place(const QString &s,double &lat,double &lon,double &h)
{
    const QStringList f=s.split(',');
    if(f.size()<2)return false;
    bool a=false,b=false;
    lat=f[0].trimmed().toDouble(&a);
    lon=f[1].trimmed().toDouble(&b);
    h=qQNaN();
    if(f.size()>2)
    {
        static const QRegularExpression num("^\\s*([-+]?\\d+(?:\\.\\d+)?)");
        const QRegularExpressionMatch m=num.match(f[2]);
        if(m.hasMatch())h=m.captured(1).toDouble();
    }
    return a&&b;
}

void known_from_json(const QJsonValue &v,Scrubber &sc,int depth=0)
{
    if(depth>6)return;
    if(v.isObject())
    {
        const QJsonObject o=v.toObject();
        if(o.contains("lat")&&o.contains("lon"))sc.add_known(o.value("lat").toDouble(qQNaN()),o.value("lon").toDouble(qQNaN()),
                                                             o.value("height").toDouble(qQNaN()));
        for(auto it=o.begin();it!=o.end();++it)known_from_json(it.value(),sc,depth+1);
    }
    else if(v.isArray())for(const QJsonValue &x:v.toArray())known_from_json(x,sc,depth+1);
}

QString cpu_name()
{
#ifdef DIAG_X86
    unsigned a=0,b=0,c=0,d=0;
    if(__get_cpuid(0x80000000,&a,&b,&c,&d)&&(a>=0x80000004))
    {
        char s[49]={0};
        for(unsigned i=0;i<3;i++)
        {
            __get_cpuid(0x80000002+i,&a,&b,&c,&d);
            std::memcpy(s+16*i,&a,4);
            std::memcpy(s+16*i+4,&b,4);
            std::memcpy(s+16*i+8,&c,4);
            std::memcpy(s+16*i+12,&d,4);
        }
        const QString name=QString::fromLatin1(s).simplified();
        if(!name.isEmpty())return name;
    }
#endif
#ifdef Q_OS_LINUX
    QFile f("/proc/cpuinfo");
    if(f.open(QIODevice::ReadOnly))
        for(const QByteArray &l:f.readAll().split('\n'))
            if(l.startsWith("model name")||l.startsWith("Model")||l.startsWith("Hardware"))return QString::fromUtf8(l.mid(l.indexOf(':')+1)).trimmed();
#endif
    return QSysInfo::currentCpuArchitecture();
}

QString cpu_features()
{
#ifdef DIAG_X86
    __builtin_cpu_init();
    const auto yes=[](bool b){return QString(b?"yes":"no");};
    return QString("AVX2 %1, AVX %2, FMA %3, SSE4.2 %4, AVX-512F %5")
        .arg(yes(__builtin_cpu_supports("avx2")),yes(__builtin_cpu_supports("avx")),yes(__builtin_cpu_supports("fma")),
             yes(__builtin_cpu_supports("sse4.2")),yes(__builtin_cpu_supports("avx512f")));
#else
#ifdef Q_OS_LINUX
    QFile f("/proc/cpuinfo");
    if(f.open(QIODevice::ReadOnly))
        for(const QByteArray &l:f.readAll().split('\n'))
            if(l.startsWith("flags")||l.startsWith("Features"))
                return "flags: "+QString::fromUtf8(l.mid(l.indexOf(':')+1)).simplified()+" (AVX2 "+(l.contains(" avx2")?"yes":"no")+")";
#endif
    return QString("not an x86 CPU: no AVX2");
#endif
}

QString memory_text()
{
#ifdef Q_OS_LINUX
    QFile f("/proc/meminfo");
    if(f.open(QIODevice::ReadOnly))
    {
        qint64 total=0,avail=0;
        for(const QByteArray &l:f.readAll().split('\n'))
        {
            if(l.startsWith("MemTotal:"))total=l.mid(9).trimmed().split(' ').value(0).toLongLong()*1024;
            if(l.startsWith("MemAvailable:"))avail=l.mid(13).trimmed().split(' ').value(0).toLongLong()*1024;
        }
        return QString("%1, %2 available").arg(human(total),human(avail));
    }
#endif
#ifdef Q_OS_WIN
    MEMORYSTATUSEX m;
    m.dwLength=sizeof m;
    if(GlobalMemoryStatusEx(&m))return QString("%1, %2 available").arg(human((qint64)m.ullTotalPhys),human((qint64)m.ullAvailPhys));
#endif
    return QString("not known");
}

//(SDRplay's API where the receiver looks for it: on Windows beside it,
//where SDRplay's installer puts it, then on PATH (sdrplay_dynload.cpp); on
//Linux, the libraries' folders (the receiver links it))
QString sdrplay_api(const QString &program)
{
#ifdef Q_OS_WIN
    QStringList tries;
    if(!program.isEmpty())tries<<QFileInfo(program).absolutePath()+"/sdrplay_api.dll";
    tries<<"C:/Program Files/SDRplay/API/x64/sdrplay_api.dll";
    for(const QString &d:qEnvironmentVariable("PATH").split(';',Qt::SkipEmptyParts))
        if(QDir::isAbsolutePath(d))tries<<QDir(d).filePath("sdrplay_api.dll");
    for(const QString &t:tries)if(QFileInfo(t).isFile())return QDir::toNativeSeparators(t);
    return QString();
#else
    (void)program;
    QStringList dirs=qEnvironmentVariable("LD_LIBRARY_PATH").split(':',Qt::SkipEmptyParts);
    dirs<<"/usr/local/lib"<<"/usr/local/lib64"<<"/usr/lib"<<"/usr/lib64"<<"/usr/lib/x86_64-linux-gnu"
        <<"/usr/lib/aarch64-linux-gnu"<<"/usr/lib/arm-linux-gnueabihf";
    for(const QString &d:dirs)
    {
        const QStringList f=QDir(d).entryList({"libsdrplay_api.so*"},QDir::Files|QDir::System);
        if(!f.isEmpty())return QDir(d).filePath(f.first());
    }
    return QString();
#endif
}

//(SDRplay's service, which its API talks to: running or not; Linux only)
QString sdrplay_service()
{
#ifdef Q_OS_LINUX
    for(const QString &p:QDir("/proc").entryList(QDir::Dirs|QDir::NoDotAndDotDot))
    {
        bool ok=false;
        p.toInt(&ok);
        if(!ok)continue;
        QFile f("/proc/"+p+"/comm");
        if(f.open(QIODevice::ReadOnly)&&f.readAll().startsWith("sdrplay_apiServ"))return "running";
    }
    return "not running";
#else
    return QString();
#endif
}

//(the serial ports, as the receiver lists them (--list-serial): "name  what")
QStringList serial_ports(const QString &program)
{
    QStringList v;
    for(const QString &line:program_output(program,{"--list-serial"},3000).split('\n',Qt::SkipEmptyParts))
    {
        const QStringList f=line.trimmed().split('\t');
        if(f.isEmpty()||f[0].isEmpty())continue;
        v<<((f.size()>1)&&!f[1].trimmed().isEmpty()?f[0]+"  "+f[1].trimmed():f[0]);
    }
    return v;
}

//(the USB devices, Linux: vendor:product and their names, no serial numbers)
QString usb_devices()
{
#ifdef Q_OS_LINUX
    QStringList v;
    const QDir d("/sys/bus/usb/devices");
    for(const QString &e:d.entryList(QDir::Dirs|QDir::NoDotAndDotDot|QDir::System))
    {
        auto read=[&](const char *what){QFile f(d.filePath(e)+"/"+what);return f.open(QIODevice::ReadOnly)?QString::fromUtf8(f.readAll()).trimmed():QString();};
        const QString vid=read("idVendor"),pid=read("idProduct");
        if(vid.isEmpty()||(read("bDeviceClass")=="09"))continue;
        v<<QString("%1:%2  %3 %4").arg(vid,pid,read("manufacturer"),read("product")).trimmed();
    }
    v.sort();
    return v.isEmpty()?QString("  (none, or not readable)\n"):"  "+v.join("\n  ")+"\n";
#else
    return QString("  (not listed on this system)\n");
#endif
}

QString curl_path(QString *how=nullptr)
{
    const QString env=qEnvironmentVariable("GNSS_CURL");
    if(!env.isEmpty())
    {
        if(how)*how="GNSS_CURL";
        return env;
    }
#ifdef Q_OS_WIN
    //(System32's by its full path, as the receiver and gnss_ppp run it
    //(bias_fetch.cpp curl_command); else the first in PATH's full folders)
    wchar_t dir[MAX_PATH+1];
    const UINT n=GetSystemDirectoryW(dir,MAX_PATH);
    if((n>0)&&(n<MAX_PATH))
    {
        const QString s=QString::fromWCharArray(dir,(int)n)+"\\curl.exe";
        if(QFileInfo(s).isFile())
        {
            if(how)*how="System32";
            return s;
        }
    }
    for(QString d:qEnvironmentVariable("PATH").split(';',Qt::SkipEmptyParts))
    {
        if(d.startsWith('"')&&d.endsWith('"'))d=d.mid(1,d.size()-2);
        if(!QDir::isAbsolutePath(d))continue;
        const QString c=QDir(d).filePath("curl.exe");
        if(QFileInfo(c).isFile())
        {
            if(how)*how="PATH";
            return QDir::toNativeSeparators(c);
        }
    }
    return QString();
#else
    if(how)*how="PATH";
    return QStandardPaths::findExecutable("curl");
#endif
}

//(the folder or, if it isn't there yet, the nearest one above it that is)
QString existing(const QString &dir)
{
    QString d=QDir::cleanPath(dir);
    for(int i=0;(i<64)&&!d.isEmpty();i++)
    {
        if(QFileInfo(d).isDir())return d;
        const QString up=QFileInfo(d).absolutePath();
        if(up==d)break;
        d=up;
    }
    return QString();
}

bool can_write(const QString &dir,QString &error)
{
    QTemporaryFile f(QDir(dir).filePath("jgnss_write_test_XXXXXX"));
    if(!f.open())
    {
        error=f.errorString();
        return false;
    }
    const bool ok=(f.write("x",1)==1)&&f.flush();
    if(!ok)error=f.errorString();
    return ok;
}

QString receiver_build(const QString &program,QString *git=nullptr)
{
    const QStringList w=program_output(program,{"--version"},3000).split('\n').value(0).split(' ');
    if((w.size()>=3)&&(w[0]=="gnss_receiver"))
    {
        if(git)*git=w[2];
        return w[1];
    }
    return QString();
}

QVector<CheckFn> &hooks()
{
    static QVector<CheckFn> v;
    return v;
}

}

void add_check(const CheckFn &f)
{
    hooks().push_back(f);
}

const QVector<CheckFn> &extra_checks()
{
    return hooks();
}

//=============================================================== the checks

void caster_address(QString &host,int &port)
{
    ReceiverSettings rs;
    rs.load();
    host=rs.rtk_host.trimmed();
    port=rs.rtk_port;
}

Check caster_untested()
{
    QString host;
    int port=2101;
    caster_address(host,port);
    Check c{"caster","The NTRIP caster answers",Status::NotRun,QString(),QString()};
    if(host.isEmpty())
    {
        c.status=Status::Info;
        c.result="no caster set (Settings, Corrections)";
        return c;
    }
    c.result=QString("not tested: Test asks %1:%2 for its list of mount points").arg(host).arg(port);
    c.detail="Only when Test is pressed: the caster's sourcetable (GET /, no login), as Settings' Get the list asks. "
             "Nothing is sent otherwise.";
    return c;
}

QVector<Check> run_checks(const Inputs &in)
{
    ReceiverSettings rs;
    rs.load();
    QSettings st;
    const pppjob::Settings pp=pppjob::load_settings(st);
    QVector<Check> v;
    const QString prog=rs.find_program();
    //the receiver program
    {
        Check c{"program","The receiver program is there",Status::Ok,QString(),QString()};
        if(prog.isEmpty())
        {
            c.status=Status::Fail;
            c.result=rs.program.isEmpty()?QString("not found beside jgnss or on PATH: set it on Settings, Program")
                                         :QString("%1 isn't there (Settings, Program)").arg(rs.program);
        }
        else
        {
            QString git;
            const QString b=receiver_build(prog,&git);
            c.result=QDir::toNativeSeparators(prog);
            if(b.isEmpty())
            {
                c.status=Status::Warn;
                c.result+=": it doesn't say its build (--version)";
            }
            else
            {
                c.result+=QString(", built %1, git %2").arg(b,git);
                if(git!=QString::fromLatin1(gnss_gui::build_git))
                {
                    c.status=Status::Warn;
                    c.detail=QString("Not this GUI's build (git %1): the receiver and the GUI are meant to come from the same one.")
                             .arg(QString::fromLatin1(gnss_gui::build_git));
                }
            }
        }
        v<<c;
    }
    //the product folder
    {
        Check c{"products","The PPP product folder is writable",Status::Ok,QString(),QString()};
        const QString dir=pppjob::absolute_dir(pp.cache_dir);
        QString err;
        if(dir.isEmpty())
        {
            c.status=Status::Fail;
            c.result="no product folder set (Settings, PPP)";
        }
        else if(QFileInfo(dir).isDir())
        {
            if(can_write(dir,err))c.result="yes: "+QDir::toNativeSeparators(dir);
            else
            {
                c.status=Status::Fail;
                c.result=QString("can't write in %1: %2").arg(QDir::toNativeSeparators(dir),err);
            }
        }
        else
        {
            const QString up=existing(dir);
            if(!up.isEmpty()&&can_write(up,err))
                c.result=QString("%1 isn't there yet; it's made at the first PPP run (%2 is writable)").arg(QDir::toNativeSeparators(dir),QDir::toNativeSeparators(up));
            else
            {
                c.status=Status::Fail;
                c.result=QString("%1 isn't there, and can't be made: %2").arg(QDir::toNativeSeparators(dir),up.isEmpty()?QString("no folder above it"):err);
            }
        }
        v<<c;
    }
    //curl
    {
        Check c{"curl","curl is there (PPP's downloads)",Status::Ok,QString(),QString()};
        QString how;
        const QString cu=curl_path(&how);
        if(cu.isEmpty()||!QFileInfo(cu).isFile())
        {
            c.status=Status::Fail;
#ifdef Q_OS_WIN
            c.result="no curl.exe in System32 or on PATH (Windows 10 1803 and later have it): PPP can't download its products";
#else
            c.result="no curl on PATH: install it (sudo apt install curl); PPP can't download its products";
#endif
            if(!cu.isEmpty())c.result=QString("%1 (%2) isn't there").arg(cu,how);
        }
        else
        {
            c.result=QString("%1 (%2)").arg(QDir::toNativeSeparators(cu),how);
#ifdef Q_OS_WIN
            if(how=="PATH")
            {
                c.status=Status::Warn;
                c.detail="Not System32's: the first on PATH is the one PPP runs. ";
            }
#endif
            //(its version: nothing goes to the network)
            c.detail+=program_output(cu,{"--version"},3000).split('\n').value(0).trimmed();
        }
        v<<c;
    }
    //the disk space
    {
        Check c{"disk","There's room on the disk",Status::Ok,QString(),QString()};
        struct Where {QString what,dir;};
        const QVector<Where> folders={{"products",pppjob::absolute_dir(pp.cache_dir)},
                                      {"RINEX",pppjob::receiver_daily_dir(st.value("run/obs_daily").toString())},
                                      {"state",rs.state_base()},
                                      {"logs",QStandardPaths::writableLocation(QStandardPaths::CacheLocation)}};
        QMap<QString,QStringList> on;     //(volume: the folders on it)
        QMap<QString,qint64> free_on;
        for(const Where &w:folders)
        {
            const QString e=existing(w.dir);
            if(e.isEmpty())continue;
            const QStorageInfo si(e);
            if(!si.isValid())continue;
            on[si.rootPath()]<<w.what;
            free_on[si.rootPath()]=si.bytesAvailable();
        }
        QStringList parts;
        qint64 least=-1;
        for(auto it=on.begin();it!=on.end();++it)
        {
            const qint64 f=free_on.value(it.key());
            parts<<QString("%1: %2 free on %3").arg(it.value().join(", "),human(f),QDir::toNativeSeparators(it.key()));
            if((least<0)||(f<least))least=f;
        }
        c.result=parts.isEmpty()?QString("no folder to look at"):parts.join("; ");
        //(a day's PPP products are a few hundred MB, a day's RINEX tens)
        if((least>=0)&&(least<1ll*1024*1024*1024))c.status=Status::Fail;
        else if((least>=0)&&(least<5ll*1024*1024*1024))c.status=Status::Warn;
        if(parts.isEmpty())c.status=Status::Info;
        c.detail="A day's PPP products are a few hundred MB; a day's RINEX at 30 s, tens of MB. Under 5 GB free is a warning, under 1 GB a failure.";
        v<<c;
    }
    //SDRplay's API
    {
        Check c{"sdrplay","SDRplay's API is installed",Status::Ok,QString(),QString()};
        const QString api=sdrplay_api(prog);
        const bool rsp=(rs.input=="sdrplay");
        if(api.isEmpty())
        {
            c.status=rsp?Status::Fail:Status::Info;
            c.result=rsp?QString("not found: the input is an RSP, which needs SDRplay's API (sdrplay.com)")
                        :QString("not found (needed only for an SDRplay RSP)");
        }
        else
        {
            c.result=QDir::toNativeSeparators(api);
            const QString svc=sdrplay_service();
            if(!svc.isEmpty())
            {
                c.result+=", its service "+svc;
                if((svc=="not running")&&rsp)c.status=Status::Warn;
            }
        }
        v<<c;
    }
    //the serial ports
    {
        Check c{"serial","The serial ports",Status::Ok,QString(),QString()};
        const bool lc29h=(rs.input=="lc29h");
        if(prog.isEmpty())
        {
            c.status=lc29h?Status::Fail:Status::Info;
            c.result="not listed: the receiver program isn't found (it lists them)";
        }
        else
        {
            const QStringList ports=serial_ports(prog);
            QStringList names;
            for(const QString &p:ports)names<<p.section("  ",0,0);
            c.detail=ports.join("; ");
            if(lc29h)
            {
                const QString want=rs.lc29h_port.trimmed().section("  ",0,0);
                if(names.contains(want))c.result=QString("the LC29H's %1 is there (%2 port%3)").arg(want).arg(ports.size()).arg(ports.size()==1?"":"s");
                else
                {
                    c.status=Status::Fail;
                    c.result=QString("the LC29H's %1 isn't there: plug it in, or choose its port (Settings, Input). There are: %2")
                             .arg(want.isEmpty()?QString("port (none chosen)"):want,names.isEmpty()?QString("none"):names.join(", "));
                }
            }
            else
            {
                c.status=names.isEmpty()?Status::Info:Status::Ok;
                c.result=names.isEmpty()?QString("none"):QString("%1: %2").arg(names.size()).arg(names.join(", "));
            }
        }
        v<<c;
    }
    //the LINZ login: set or not, never what it is
    {
        Check c{"linz","The LINZ login is set",Status::Info,QString(),QString()};
        const bool linz=rs.rtk_host.contains("linz.govt.nz",Qt::CaseInsensitive);
        const bool user=!rs.rtk_user.trimmed().isEmpty(),pass=!rs.rtk_password.isEmpty();
        const bool set=user&&pass;
        c.result=set?QString("yes"):QString("no");
        if(!set)c.result+=QString(" (%1)").arg(!user&&!pass?QString("no user name or password"):(user?QString("no password"):QString("no user name")));
        const bool used=rs.rtk&&(rs.rtk_source=="caster")&&linz;
        if(used)c.status=set?Status::Ok:Status::Fail;
        else c.result+=linz?QString("; RTK from LINZ isn't on"):QString("; the corrections aren't LINZ's");
        c.detail="Only whether it's set: the user name and password themselves are never shown or put in the report.";
        v<<c;
    }
    v<<caster_untested();
    for(const CheckFn &f:extra_checks())v<<f(in);
    return v;
}

//=============================================================== the report

static QByteArray settings_text(QSettings &st,bool round)
{
    QStringList keys=st.allKeys();
    keys.sort();
    QString t="# JGNSS's settings, every key as it's stored. Passwords, user names and keys are taken out:\n"
              "# \"(removed: set)\" has one, \"(empty)\" hasn't.\n";
    QString group="\x01";
    for(const QString &k:keys)
    {
        const QString g=k.contains('/')?k.section('/',0,-2):QString();
        if(g!=group)
        {
            t+="\n["+(g.isEmpty()?QString("general"):g)+"]\n";
            group=g;
        }
        const QVariant v=st.value(k);
        QString val;
        if(is_secret_key(k)||is_identity_key(k))val=v.toString().isEmpty()?QString("(empty)"):QString("(removed: set)");
        else if(v.userType()==QMetaType::QByteArray)val=QString("(%1 bytes of binary)").arg(v.toByteArray().size());
        else if(v.userType()==QMetaType::QStringList)val=v.toStringList().join(", ");
        else val=v.toString();
        //(the map's centre, world pixels: rounded as positions are)
        if(round&&((k=="map/cx")||(k=="map/cy")))
        {
            bool ok=false;
            const double x=val.toDouble(&ok);
            if(ok)val=QString::number(Scrubber::round_degrees(x),'f',2);
        }
        val.replace('\n',"\\n");
        t+=k.section('/',-1)+" = "+val+"\n";
    }
    return t.toUtf8();
}

static QString versions_text(const Inputs &in,const ReceiverSettings &rs)
{
    QString t;
    auto line=[&](const QString &a,const QString &b){t+=a.leftJustified(24)+b+"\n";};
    line("report made",when(QDateTime::currentDateTimeUtc()));
    line("JGNSS",QString("built %1, git %2").arg(build_when(QString::fromLatin1(gnss_gui::build_time_utc)),QString::fromLatin1(gnss_gui::build_git)));
    const QString prog=rs.find_program();
    if(prog.isEmpty())line("the receiver program","not found"+(rs.program.isEmpty()?QString():" (set to "+rs.program+")"));
    else
    {
        const QString v=program_output(prog,{"--version"},3000).split('\n').value(0).trimmed();
        line("the receiver program",QDir::toNativeSeparators(prog));
        line("",v.isEmpty()?QString("(it doesn't say its build)"):version_line(v));
    }
    const QJsonObject h=QJsonDocument::fromJson(in.hello).object();
    if(h.isEmpty())line("the running receiver",in.connected_to.isEmpty()?QString("not connected"):"connected to "+in.connected_to+", no hello");
    else
    {
        line("the running receiver",QString("%1, built %2, git %3%4").arg(in.connected_to.isEmpty()?QString("not connected now (its last hello)"):"connected to "+in.connected_to,
                                                                          build_when(h.value("build").toString()),h.value("git").toString(),
                                                                          in.started_here?QString(", started from this GUI"):QString()));
        line("",QString("input %1, %2 MS/s, protocol %3").arg(h.value("input").toString()).arg(h.value("fs").toDouble()/1e6).arg(h.value("protocol").toInt()));
    }
    line("Qt",QString("built with %1, running %2%3").arg(QString::fromLatin1(QT_VERSION_STR),QString::fromLatin1(qVersion()),
                                                      qobject_cast<QGuiApplication*>(QCoreApplication::instance())?", platform "+QGuiApplication::platformName():QString()));
    line("OS",QString("%1 (%2 %3), %4").arg(QSysInfo::prettyProductName(),QSysInfo::kernelType(),QSysInfo::kernelVersion(),QSysInfo::currentCpuArchitecture()));
    line("built for",QSysInfo::buildAbi());
    line("CPU",QString("%1, %2 threads").arg(cpu_name()).arg(QThread::idealThreadCount()));
    line("",cpu_features());
    line("memory",memory_text());
    QSettings st;
#ifdef Q_OS_WIN
    line("settings",st.format()==QSettings::NativeFormat?"the registry: HKEY_CURRENT_USER\\Software\\"+QCoreApplication::organizationName()+"\\"+QCoreApplication::applicationName()
                                                         :QDir::toNativeSeparators(st.fileName()));
#else
    line("settings",QDir::toNativeSeparators(st.fileName()));
#endif
    line("logs (cache)",QDir::toNativeSeparators(in.log_dir.isEmpty()?QStandardPaths::writableLocation(QStandardPaths::CacheLocation):in.log_dir));
    line("survey points (data)",QDir::toNativeSeparators(QStandardPaths::writableLocation(QStandardPaths::AppDataLocation)));
    line("state",QDir::toNativeSeparators(rs.no_state?QString("none (--no-state)"):rs.input_state_dir()));
    return t;
}

static QString devices_text(const ReceiverSettings &rs)
{
    QString t;
    const QString prog=rs.find_program();
    t+="The input chosen in Settings: "+rs.input;
    if(rs.input=="sdrplay")t+=rs.serial.trimmed().isEmpty()?QString(" (the first RSP)"):" (serial "+rs.serial.trimmed()+")";
    if(rs.input=="rtlsdr")t+=rs.rtl_serial.trimmed().isEmpty()?QString(" (the first dongle)"):" (serial "+rs.rtl_serial.trimmed()+")";
    if(rs.input=="lc29h")t+=QString(" on %1 at %2 baud").arg(rs.lc29h_port.trimmed().isEmpty()?QString("(no port)"):rs.lc29h_port.trimmed()).arg(rs.lc29h_baud);
    t+="\n\nSerial ports (the receiver's --list-serial):\n";
    if(prog.isEmpty())t+="  (the receiver program isn't found)\n";
    else
    {
        const QStringList p=serial_ports(prog);
        t+=p.isEmpty()?QString("  (none)\n"):"  "+p.join("\n  ")+"\n";
    }
    const QString api=sdrplay_api(prog);
    t+="\nSDRplay's API: "+(api.isEmpty()?QString("not found"):QDir::toNativeSeparators(api));
    const QString svc=sdrplay_service();
    if(!svc.isEmpty())t+=", its service "+svc;
    t+="\n\nUSB devices (vendor:product, maker, name):\n"+usb_devices();
    return t;
}

static QString selftest_text(const QVector<Check> &checks)
{
    QString t="The self-test (Help, Save a diagnostic report, Self-test), as it was when the report was made.\n\n";
    if(checks.isEmpty())t+="(not run)\n";
    for(const Check &c:checks)
    {
        t+=QString("[%1] %2: %3\n").arg(status_word(c.status),-7).arg(c.name,c.result);
        if(!c.detail.isEmpty())t+="          "+c.detail+"\n";
    }
    return t;
}

Report build(const Inputs &in,const Options &o)
{
    Report r;
    ReceiverSettings rs;
    rs.load();
    const MapSettings ms=MapSettings::load();
    QSettings st;
    const pppjob::Settings pp=pppjob::load_settings(st);
    Scrubber sc;
    sc.set_round_positions(!o.exact_positions);
    sc.set_home(QDir::homePath());
    //the secrets: each setting that holds one, as stored (a protected
    //one's blob too) and as it opens; a password typed in More options; a
    //URL's user and password in any setting; the receiver's password
    //variables, if they're set here
    for(const QString &k:st.allKeys())
    {
        const QString v=st.value(k).toString();
        if(is_secret_key(k))sc.add_secret(v);
        else if(is_identity_key(k))sc.add_identity(v);
        static const QRegularExpression url_user("[A-Za-z][A-Za-z0-9+.-]*://([^/@\\s:\"']+)(?::([^/@\\s\"']*))?@");
        QRegularExpressionMatchIterator it=url_user.globalMatch(v);
        while(it.hasNext())
        {
            const QRegularExpressionMatch m=it.next();
            sc.add_identity(QUrl::fromPercentEncoding(m.captured(1).toUtf8()));
            sc.add_secret(QUrl::fromPercentEncoding(m.captured(2).toUtf8()));
        }
    }
    sc.add_secret(rs.ntrip_password);
    sc.add_secret(rs.rtk_password);
    sc.add_secret(ms.lds_key);
    sc.add_secret(ms.basemaps_key);
    sc.add_identity(rs.ntrip_user);
    sc.add_identity(rs.rtk_user);
    {
        static const QRegularExpression typed("--ntrip-user(?:=|\\s+)([^\\s\"']+)");
        QRegularExpressionMatchIterator it=typed.globalMatch(rs.extra);
        while(it.hasNext())
        {
            const QString v=it.next().captured(1);
            sc.add_identity(v.section(':',0,0));
            if(v.contains(':'))sc.add_secret(v.section(':',1));
        }
    }
    for(const char *e:{"GNSS_NTRIP_CASTER_PASSWORD","GNSS_NTRIP_PASSWORD"})sc.add_secret(qEnvironmentVariable(e));
    sc.add_identity(qEnvironmentVariable("GNSS_NTRIP_USER"));

    //what goes in, as it is: scrubbed below, once every place in it is known
    const QDateTime now=QDateTime::currentDateTime();
    //(a name made from the disk's (a state folder's, a result's) that a zip
    //can't hold (a colon, as Linux allows, a backslash) goes in with those
    //made '_', said: until 8 Dec one such folder made the whole report fail)
    auto add=[&](const QString &name,const QByteArray &data,const QString &about,const QDateTime &t=QDateTime())
    {
        QString n=name;
        if(!zipwriter::name_ok(n))
        {
            n=zipwriter::clean_name(n);
            r.notes<<QString("\"%1\" can't be a name in a zip (a colon, a backslash or the like): it's \"%2\" in this one.")
                     .arg(name,n);
        }
        r.files.push_back({n,data,t.isValid()?t:now,about});
    };
    add("versions.txt",versions_text(in,rs).toUtf8(),"the builds, Qt, the OS, the CPU (AVX2), the memory");
    add("selftest.txt",selftest_text(in.checks).toUtf8(),"the self-test's results");
    add("settings.txt",settings_text(st,!o.exact_positions),"every setting, passwords, user names and keys taken out");
    {
        QStringList g=in.gui_log;
        if(g.size()>5000)g=g.mid(g.size()-5000);
        add("gui_log.txt",(g.join('\n')+"\n").toUtf8(),QString("the Log tab's last %1 lines").arg(g.size()));
    }
    const QString logs=in.log_dir.isEmpty()?QStandardPaths::writableLocation(QStandardPaths::CacheLocation):in.log_dir;
    for(const QString &n:{QString("receiver.log"),QString("receiver.old.log"),QString("ppp.log"),QString("ppp.old.log")})
    {
        const QFileInfo fi(QDir(logs).filePath(n));
        if(!fi.isFile())continue;
        const QString what=n.startsWith("receiver")?QString("the receiver's"):QString("gnss_ppp's");
        add("logs/"+n,read_capped(fi.filePath(),log_head,log_tail),
            QString("%1 output%2 (%3%4)").arg(what,n.contains(".old")?QString(", the run before"):QString(),human(fi.size()),
                                              fi.size()>log_head+log_tail?QString(", its start and end"):QString()),fi.lastModified());
    }
    if(!in.hello.isEmpty()||!in.snapshots.isEmpty())
    {
        QByteArray s;
        if(!in.hello.isEmpty())s+=in.hello.trimmed()+"\n";
        for(const QByteArray &x:in.snapshots)s+=x.trimmed()+"\n";
        add("snapshots.jsonl",s,QString("the receiver's hello and its last %1 snapshot%2").arg(in.snapshots.size()).arg(in.snapshots.size()==1?"":"s"));
    }
    else r.notes<<"No snapshots: the GUI hasn't heard from a receiver since it started.";
    //(the state: each input's folder's text files that say where it was and
    //what it learnt, and the folders' listing)
    if(!rs.no_state||QFileInfo(rs.state_base()).isDir())
    {
        const QString base=rs.state_base();
        QStringList dirs{QString()};
        for(const QString &d:QDir(base).entryList(QDir::Dirs|QDir::NoDotAndDotDot))if(!private_name(d))dirs<<d;
        for(const QString &d:dirs)
            for(const QString &f:{QString("last_fix.txt"),QString("base_position.txt"),QString("rtk_known.txt"),QString("sbas_geo.txt")})
            {
                const QFileInfo fi(QDir(base).filePath(d.isEmpty()?f:d+"/"+f));
                if(!fi.isFile()||(fi.size()>256*1024))continue;
                QFile in_f(fi.filePath());
                if(!in_f.open(QIODevice::ReadOnly))continue;
                add("state/"+(d.isEmpty()?f:d+"/"+f),in_f.readAll(),"the state: "+(d.isEmpty()?QString("its folder"):d),fi.lastModified());
            }
        add("state/listing.txt",listing(base,true,3000).toUtf8(),"the state's files: names, sizes, dates");
    }
    if(!rs.nmea.isEmpty()&&(rs.nmea!="-"))
    {
        const QString f=pppjob::receiver_path(rs.nmea);
        if(QFileInfo(f).isFile())add("nmea_tail.txt",tail_lines(f,200,64*1024),"the NMEA file's last lines",QFileInfo(f).lastModified());
    }
    const QString cache=pppjob::absolute_dir(pp.cache_dir);
    {
        QFileInfoList res=QDir(pppjob::results_dir(cache)).entryInfoList({"RESULT_*.json"},QDir::Files,QDir::Time);
        for(int i=0;(i<res.size())&&(i<3);i++)
        {
            if(res[i].size()>1024*1024)continue;
            QFile f(res[i].filePath());
            if(f.open(QIODevice::ReadOnly))add("ppp/"+res[i].fileName(),f.readAll(),"a PPP result (the newest three)",res[i].lastModified());
        }
    }
    add("products.txt",("The PPP product cache (Settings, PPP): names, sizes and dates, not the files.\n\n"+listing(cache,true,20000)).toUtf8(),
        "the product cache's listing");
    {
        QString t="The RINEX folders: names only.\n\n";
        const QString daily=pppjob::receiver_daily_dir(st.value("run/obs_daily").toString());
        t+="The receiver's daily files (Settings, PPP):\n"+listing(daily,false,5000,false);
        if(!pppjob::same_dir(pp.station_dir,daily))t+="\nThe folder PPP processes:\n"+listing(pp.station_dir,false,5000,false);
        add("rinex.txt",t.toUtf8(),"the RINEX folders' names");
    }
    add("devices.txt",devices_text(rs).toUtf8(),"the serial ports, SDRplay's API, USB devices");

    //every place in it known to be the user's: the settings', the
    //snapshots', the survey points', and any found in the files themselves
    if(!o.exact_positions)
    {
        double lat=0,lon=0,h=0;
        for(const QString &p:{rs.approx,rs.ref,rs.base})if(parse_place(p,lat,lon,h))sc.add_known(lat,lon,h);
        if(st.contains("map/pin_lat"))sc.add_known(st.value("map/pin_lat").toDouble(),st.value("map/pin_lon").toDouble());
        if(st.contains("map/cx")&&st.contains("map/cy"))
        {
            const double x=st.value("map/cx").toDouble(),y=st.value("map/cy").toDouble();
            sc.add_known(std::atan(std::sinh(M_PI-2.0*M_PI*y/256.0))*180.0/M_PI,x/256.0*360.0-180.0);
        }
        for(const QPointF &p:in.known)sc.add_known(p.x(),p.y());
        for(const QByteArray &s:in.snapshots)known_from_json(QJsonDocument::fromJson(s).object(),sc);
        for(const File &f:r.files)sc.learn(QString::fromUtf8(f.data));
    }
    for(File &f:r.files)f.data=sc.bytes(f.data);
    for(QString &n:r.notes)n=sc.text(n);

    //and what it is
    QString t=QString("JGNSS's diagnostic report, made %1 (Help, Save a diagnostic report).\n\n").arg(when(QDateTime::currentDateTimeUtc()));
    t+="What's in it:\n";
    for(const File &f:r.files)t+=QString("  %1 %2\n").arg(f.name,-24).arg(f.about);
    t+="\nTaken out, wherever they were: passwords, user names and keys (the caster's and the corrections' (LINZ's) logins, "
       "the LINZ Data Service key, anything kept protected), in any form. The LINZ login file and .netrc are never read. "
       "The home folder is written ~.\n";
    if(o.exact_positions)t+="\nPositions: EXACT, as asked (Include exact positions).\n";
    else t+=QString("\nPositions: rounded to about 1 km: latitudes and longitudes to 0.01 degree; east, north, ECEF and RTK's line from "
                    "the base to 1 km; the map's centre to 0.01 world pixel. Heights are kept. (%1 place%2 known to be yours were "
                    "looked for in every form.) Names you typed (survey points, mount points) are as you typed them.\n")
                   .arg(sc.known_count()).arg(sc.known_count()==1?"":"s");
    for(const QString &n:r.notes)t+="\n"+n+"\n";
    r.files.prepend({"README.txt",sc.bytes(t.toUtf8()),now,"what this is, and what was taken out or rounded"});
    return r;
}

}
