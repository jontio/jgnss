#ifndef GNSS_GUI_ZIPWRITER_H
#define GNSS_GUI_ZIPWRITER_H

//A small zip writer, for the diagnostic report (Help, Save a diagnostic
//report...): Qt has no public one, and src/gnss/zip_archive.h only reads.
//Each member is deflated through zlib (raw deflate, method 8) when that
//makes it smaller, else stored (method 0); built without zlib, all are
//stored. Names are UTF-8 (flag bit 11), times the members' own (local
//time, DOS's 2 s steps), the CRC-32 zip_archive's. No ZIP64: a report is a
//few MB, and a zip past 4 GB or 65,535 members is refused. Any unzip,
//Windows' Explorer and zip_archive.h (the tests) read it.

#include <QByteArray>
#include <QDateTime>
#include <QString>
#include <QVector>

namespace zipwriter {

struct Member
{
    QString name;           //(its path in the zip: '/' between folders, nothing before the first)
    QByteArray data;
    QDateTime modified;     //(invalid: now)
};

//(the zip's bytes, every member stored if DEFLATE is false. Empty, ERROR
//saying why, for a name that's empty, absolute, has a backslash, a colon,
//a control character or "..", a name twice, or a zip too big without ZIP64)
QByteArray make(const QVector<Member> &members,QString &error,bool deflate=true);
//(a name make takes)
bool name_ok(const QString &name);
//(NAME as make takes it: a colon, backslash or control character a '_',
//empty parts dropped, "." and ".." parts '_'; a name of nothing "_")
QString clean_name(const QString &name);
//(made and written to PATH whole, or not at all: QSaveFile)
bool save(const QString &path,const QVector<Member> &members,QString &error,bool deflate=true);
//(whether this build deflates: built with zlib)
bool can_deflate();

}

#endif
