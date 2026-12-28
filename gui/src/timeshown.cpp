#include "timeshown.h"

#include <QRegularExpression>
#include <QSettings>
#include <cmath>
#include <cstdlib>

namespace {
bool loaded=false,chosen_local=false;
//(the tests' stand-in for the computer's zone)
bool zone_set=false;
QTimeZone zone_given;

QTimeZone local_zone()
{
    return zone_set?zone_given:QTimeZone::systemTimeZone();
}

//(a UTC format's local one: without its year, "d MMM yyyy HH:mm" to "d MMM
//HH:mm"; a time alone stays as it is)
QString local_format_of(const QString &format)
{
    QString f=format;
    static const QRegularExpression year("\\s*yyyy");
    f.remove(year);
    return f.trimmed();
}
}

TimeShown *TimeShown::shared()
{
    static TimeShown *t=new TimeShown();
    return t;
}

bool TimeShown::saved_choice(const QSettings &st)
{
    if(st.contains(key))return st.value(key,false).toBool();
    //(the earlier "Show times in": local time chosen is local time shown,
    //now in brackets after UTC)
    return st.value(old_key).toString()=="local";
}

void TimeShown::load()
{
    loaded=true;
    chosen_local=saved_choice(QSettings());
}

bool TimeShown::local_too()
{
    if(!loaded)load();
    return chosen_local;
}

void TimeShown::set_local_too(bool on)
{
    const bool was=local_too();
    chosen_local=on;
    loaded=true;
    if(was!=on)emit shared()->changed();
}

void TimeShown::set_local_zone(const QTimeZone &z)
{
    zone_set=z.isValid();
    zone_given=z;
    emit shared()->changed();
}

QString TimeShown::local_label(const QDateTime &t)
{
    const QDateTime l=(t.isValid()?t:QDateTime::currentDateTimeUtc()).toTimeZone(local_zone());
    const QString a=l.timeZoneAbbreviation();
    //("NZDT", "AEST", "GMT"; not "+13" or "-03", which some zones have, nor
    //Windows' "New Zealand Daylight Time"; and not "UTC", which would read
    //as the time before the bracket)
    static const QRegularExpression short_name("^[A-Z]{2,5}$");
    if(short_name.match(a).hasMatch()&&(a!="UTC"))return a;
    return offset_text(l);
}

QString TimeShown::offset_text(const QDateTime &t)
{
    const QDateTime at=t.isValid()?t:QDateTime::currentDateTimeUtc();
    const int s=local_zone().offsetFromUtc(at);
    const int m=std::abs(s)/60;
    QString o=QString("UTC%1%2").arg((s<0)?"-":"+").arg(m/60);
    if(m%60)o+=QString(":%1").arg(m%60,2,10,QChar('0'));
    return o;
}

QString TimeShown::utc_text(const QDateTime &t,const QString &format)
{
    if(!t.isValid())return QString("-");
    return t.toUTC().toString(format)+" UTC";
}

QString TimeShown::local_part(const QDateTime &t,const QString &local_format)
{
    if(!t.isValid()||!local_too())return QString();
    return " ("+t.toTimeZone(local_zone()).toString(local_format)+" "+local_label(t)+")";
}

QString TimeShown::text(const QDateTime &t,const QString &format,const QString &local_format)
{
    if(!t.isValid())return QString("-");
    return utc_text(t,format)+local_part(t,local_format.isEmpty()?local_format_of(format):local_format);
}

QString TimeShown::both(const QDateTime &t,const QString &format)
{
    if(!t.isValid())return QString("-");
    const QString off=offset_text(t),name=local_label(t);
    return utc_text(t,format)+" ("+t.toTimeZone(local_zone()).toString(format)+" "+name+
           ((name==off)?QString():", "+off)+")";
}

QString TimeShown::time(const QDateTime &t,bool seconds)
{
    return text(t,seconds?"HH:mm:ss":"HH:mm");
}

QString TimeShown::date_time(const QDateTime &t,bool seconds)
{
    return text(t,seconds?"d MMM yyyy HH:mm:ss":"d MMM yyyy HH:mm");
}

QString TimeShown::when(const QDateTime &t,bool seconds)
{
    if(!t.isValid())return QString("-");
    const bool today=(t.toUTC().date()==QDateTime::currentDateTimeUtc().date());
    const QString hm=seconds?"HH:mm:ss":"HH:mm";
    //(the local bracket with its own day when the UTC one has a day)
    return text(t,today?hm:"d MMM "+hm);
}

QString TimeShown::range(const QDateTime &from,const QDateTime &to,bool seconds)
{
    if(!from.isValid()||!to.isValid())return QString("-");
    const QString f=seconds?"HH:mm:ss":"HH:mm";
    //(an en dash between, as a span; within one day the short form,
    //"08:16–18:40 UTC"; across a midnight both ends dated, the dash spaced,
    //"5 Dec 23:59 – 6 Dec 23:59 UTC" (until 9 Dec 2026 afternoon "23:59–
    //23:59 UTC", a whole GPS day's, which read as a bug). Cut to the minute
    //(or second) as Qt writes them: both ends cut alike, a whole day reads
    //24 h, not a minute less)
    const QString dash=QString::fromUtf8("–");
    auto span=[&](const QDateTime &a,const QDateTime &b,const QString &a_label)
    {
        const QString la=a_label.isEmpty()?QString():" "+a_label;
        if(a.date()==b.date())return a.toString(f)+la+dash+b.toString(f);
        return a.toString("d MMM "+f)+la+" "+dash+" "+b.toString("d MMM "+f);
    };
    QString t=span(from.toUTC(),to.toUTC(),QString())+" UTC";
    if(local_too())
    {
        const QTimeZone z=local_zone();
        const QString a=local_label(from),b=local_label(to);
        t+=" ("+span(from.toTimeZone(z),to.toTimeZone(z),(a==b)?QString():a)+" "+b+")";
    }
    return t;
}

QDateTime TimeShown::from_mjd(double mjd)
{
    if(!std::isfinite(mjd))return QDateTime();
    return QDateTime::fromMSecsSinceEpoch((qint64)std::llround((mjd-40587.0)*86400000.0),QTimeZone::utc());
}

QDateTime TimeShown::from_utc_iso(const QString &s)
{
    if((s.size()<19)||(s[10]!=QChar('T')))return QDateTime();
    //(read as UTC whatever follows the seconds, its date and time apart:
    //never through local time, where one in the hour daylight saving skips
    //(New Zealand's 02:00-03:00 on its last Sunday of September) was moved
    //an hour or lost. Until 9 Dec 2026 it was read as local time first)
    const QDate d=QDate::fromString(s.left(10),"yyyy-MM-dd");
    const QTime t=QTime::fromString(s.mid(11,8),"HH:mm:ss");
    if(!d.isValid()||!t.isValid())return QDateTime();
    return QDateTime(d,t,QTimeZone::utc());
}

QString TimeShown::local_choice_text()
{
    const QDateTime now=QDateTime::currentDateTimeUtc();
    const QString name=local_label(now),off=offset_text(now);
    return (name==off)?QString("Also show local time, in brackets after UTC (%1 now)").arg(off)
                      :QString("Also show local time, in brackets after UTC (%1, %2 now)").arg(name,off);
}
