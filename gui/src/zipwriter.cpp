#include "zipwriter.h"
#include "../../src/gnss/zip_archive.h"

#include <QSaveFile>
#include <QSet>
#include <QStringList>

#ifdef GNSS_HAVE_ZLIB
#include <zlib.h>
#endif

namespace zipwriter {

bool can_deflate()
{
#ifdef GNSS_HAVE_ZLIB
    return true;
#else
    return false;
#endif
}

static void put16(QByteArray &b,quint32 v)
{
    b.append(char(v&0xff));
    b.append(char((v>>8)&0xff));
}

static void put32(QByteArray &b,quint32 v)
{
    put16(b,v&0xffff);
    put16(b,(v>>16)&0xffff);
}

//(DOS's date and time, in local time: years 1980 to 2107, seconds in 2 s
//steps; a time before 1980 is 1 January 1980)
static void dos_time(const QDateTime &when,quint16 &time,quint16 &date)
{
    const QDateTime t=when.isValid()?when.toLocalTime():QDateTime::currentDateTime();
    QDate d=t.date();
    QTime tm=t.time();
    if(d.year()<1980)
    {
        d=QDate(1980,1,1);
        tm=QTime(0,0);
    }
    if(d.year()>2107)
    {
        d=QDate(2107,12,31);
        tm=QTime(23,59,58);
    }
    time=quint16((tm.hour()<<11)|(tm.minute()<<5)|(tm.second()/2));
    date=quint16(((d.year()-1980)<<9)|(d.month()<<5)|d.day());
}

#ifdef GNSS_HAVE_ZLIB
//(raw deflate, no zlib header or trailer: zip's method 8)
static bool deflate_raw(const QByteArray &in,QByteArray &out)
{
    z_stream z{};
    if(deflateInit2(&z,Z_DEFAULT_COMPRESSION,Z_DEFLATED,-MAX_WBITS,8,Z_DEFAULT_STRATEGY)!=Z_OK)return false;
    out.resize((qsizetype)deflateBound(&z,(uLong)in.size()));
    z.next_in=reinterpret_cast<Bytef*>(const_cast<char*>(in.constData()));
    z.avail_in=(uInt)in.size();
    z.next_out=reinterpret_cast<Bytef*>(out.data());
    z.avail_out=(uInt)out.size();
    const int rc=deflate(&z,Z_FINISH);
    const uLong n=z.total_out;
    deflateEnd(&z);
    if(rc!=Z_STREAM_END)return false;
    out.resize((qsizetype)n);
    return true;
}
#endif

//(a name a zip can hold safely: relative, '/' between its parts, none of
//them "." or "..", no backslash or colon (a drive, or Windows' streams), no
//control character)
static bool good_name(const QString &n)
{
    if(n.isEmpty()||n.startsWith('/')||n.endsWith('/')||n.contains('\\')||n.contains(':'))return false;
    for(const QChar c:n)if(c.unicode()<0x20)return false;
    for(const QString &part:n.split('/'))if(part.isEmpty()||(part==".")||(part==".."))return false;
    return true;
}

bool name_ok(const QString &n)
{
    return good_name(n);
}

QString clean_name(const QString &n)
{
    QString s=n;
    for(QChar &c:s)if((c==':')||(c=='\\')||(c.unicode()<0x20))c='_';
    QStringList parts;
    for(const QString &p:s.split('/',Qt::SkipEmptyParts))parts<<(((p==".")||(p==".."))?QString("_"):p);
    const QString out=parts.join('/');
    return out.isEmpty()?QString("_"):out;
}

QByteArray make(const QVector<Member> &members,QString &error,bool deflate)
{
    error.clear();
    if(members.size()>0xffff)
    {
        error=QString("%1 files: a zip without ZIP64 holds 65,535 at most").arg(members.size());
        return QByteArray();
    }
    QByteArray zip,central;
    QSet<QString> seen;
    for(const Member &m:members)
    {
        if(!good_name(m.name))
        {
            error="a file's name can't be put in a zip as it is: \""+m.name+"\"";
            return QByteArray();
        }
        if(seen.contains(m.name))
        {
            error="two files named "+m.name;
            return QByteArray();
        }
        seen.insert(m.name);
        const QByteArray name=m.name.toUtf8();
        if((name.size()>0xffff)||(m.data.size()>(qsizetype)0x7fffffff))
        {
            error=m.name+" is too big for a zip without ZIP64";
            return QByteArray();
        }
        const quint32 crc=(quint32)gnss::zip_crc32(m.data.constData(),(size_t)m.data.size());
        QByteArray packed;
        quint16 method=0;
#ifdef GNSS_HAVE_ZLIB
        if(deflate&&!m.data.isEmpty()&&deflate_raw(m.data,packed)&&(packed.size()<m.data.size()))method=8;
#else
        (void)deflate;
#endif
        const QByteArray &body=(method==8)?packed:m.data;
        quint16 t=0,d=0;
        dos_time(m.modified,t,d);
        const qint64 offset=zip.size();
        if(offset+30+name.size()+body.size()>(qint64)0xfffffffe)
        {
            error="the report is too big for a zip without ZIP64";
            return QByteArray();
        }
        //(its local header, then its data)
        put32(zip,0x04034b50);
        put16(zip,20);              //(version needed: 2.0, deflate)
        put16(zip,0x0800);          //(the name's UTF-8)
        put16(zip,method);
        put16(zip,t);
        put16(zip,d);
        put32(zip,crc);
        put32(zip,(quint32)body.size());
        put32(zip,(quint32)m.data.size());
        put16(zip,(quint32)name.size());
        put16(zip,0);               //(no extra field)
        zip+=name;
        zip+=body;
        //(and its entry in the central directory)
        put32(central,0x02014b50);
        put16(central,20);          //(made by: MS-DOS's attributes, 2.0)
        put16(central,20);
        put16(central,0x0800);
        put16(central,method);
        put16(central,t);
        put16(central,d);
        put32(central,crc);
        put32(central,(quint32)body.size());
        put32(central,(quint32)m.data.size());
        put16(central,(quint32)name.size());
        put16(central,0);           //(extra field)
        put16(central,0);           //(comment)
        put16(central,0);           //(disk)
        put16(central,0);           //(internal attributes)
        put32(central,0);           //(external attributes)
        put32(central,(quint32)offset);
        central+=name;
    }
    const qint64 cd=zip.size();
    if(cd+central.size()+22>(qint64)0xfffffffe)
    {
        error="the report is too big for a zip without ZIP64";
        return QByteArray();
    }
    zip+=central;
    //(the end of the central directory)
    put32(zip,0x06054b50);
    put16(zip,0);
    put16(zip,0);
    put16(zip,(quint32)members.size());
    put16(zip,(quint32)members.size());
    put32(zip,(quint32)central.size());
    put32(zip,(quint32)cd);
    put16(zip,0);
    return zip;
}

bool save(const QString &path,const QVector<Member> &members,QString &error,bool deflate)
{
    const QByteArray z=make(members,error,deflate);
    if(z.isEmpty())return false;
    QSaveFile f(path);
    if(!f.open(QIODevice::WriteOnly))
    {
        error="can't write "+path+": "+f.errorString();
        return false;
    }
    if((f.write(z)!=z.size())||!f.commit())
    {
        error="can't write "+path+": "+f.errorString();
        return false;
    }
    return true;
}

}
