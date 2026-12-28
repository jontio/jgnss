#ifndef GNSS_GUI_TESTS_UNITSCAN_H
#define GNSS_GUI_TESTS_UNITSCAN_H

//The rule for lengths the GUI shows (the user, 10 Dec 2026: "0.4cm should be
//in mm. cm units should be avoided as its not a standard unit"): mm, or m
//for larger values; never cm, and not dm either (nor centimetres or
//decimetres in words). Two scanners: one over a filled screen's visible
//words (timescan.h's texts(): labels, buttons, lists, tables, tooltips...),
//and one over the GUI's sources' string literals (comments left out), which
//also covers what's painted (the plots' axes, the map's scale bar) and the
//screens a test doesn't fill.

#include "timescan.h"

#include <QDir>
#include <QFile>
#include <QPair>
#include <QRegularExpression>
#include <QStringList>
#include <QVector>

namespace unitscan {

//(why T breaks the rule, empty when it doesn't: the unit as a word, "0.4
//cm", "(cm)", "5cm", "centimetres", "decimetres", "dm")
inline QString breaks(const QString &text)
{
    const QString s=timescan::plain(text);
    static const QRegularExpression unit("(?<![A-Za-z_])(cm|dm|centimet[a-z]*|decimet[a-z]*)(?![A-Za-z_])",
                                         QRegularExpression::CaseInsensitiveOption);
    const QRegularExpressionMatch m=unit.match(s);
    if(!m.hasMatch())return QString();
    return QString("\"%1\" in \"%2\"").arg(m.captured(1),s.mid(qMax(0,(int)m.capturedStart()-40),90).simplified());
}

//(the texts of ROOT that break the rule; COUNT: how many were read)
inline QStringList check(QWidget *root,int *count=nullptr)
{
    QStringList bad;
    const QStringList all=timescan::texts(root);
    if(count)*count=all.size();
    for(const QString &t:all)
    {
        const QString why=breaks(t);
        if(!why.isEmpty())bad<<why;
    }
    return bad;
}

//(the string literals of a C++ source, each with its line: comments,
//character literals and raw strings handled)
inline QVector<QPair<int,QString>> literals(const QString &src)
{
    QVector<QPair<int,QString>> out;
    int line=1;
    const int n=src.size();
    auto word=[&](int i){return (i>=0)&&(i<n)&&(src[i].isLetterOrNumber()||(src[i]=='_'));};
    for(int i=0;i<n;)
    {
        const QChar c=src[i];
        if(c=='\n'){line++;i++;continue;}
        if((c=='/')&&(i+1<n)&&(src[i+1]=='/'))
        {
            const int j=src.indexOf('\n',i);
            i=(j<0)?n:j;
            continue;
        }
        if((c=='/')&&(i+1<n)&&(src[i+1]=='*'))
        {
            const int j=src.indexOf("*/",i+2);
            const int e=(j<0)?n:j+2;
            line+=src.mid(i,e-i).count('\n');
            i=e;
            continue;
        }
        //(a character literal; not a digit separator, 1'000)
        if((c=='\'')&&!word(i-1))
        {
            int j=i+1;
            while((j<n)&&(src[j]!='\'')){if(src[j]=='\\')j++;j++;}
            i=j+1;
            continue;
        }
        if((c=='R')&&(i+1<n)&&(src[i+1]=='"')&&!word(i-1))
        {
            const int k=src.indexOf('(',i+2);
            if(k<0)break;
            const QString end=")"+src.mid(i+2,k-i-2)+"\"";
            const int e=src.indexOf(end,k);
            if(e<0)break;
            const QString s=src.mid(k+1,e-k-1);
            out.push_back({line,s});
            line+=s.count('\n');
            i=e+end.size();
            continue;
        }
        if(c=='"')
        {
            int j=i+1;
            while((j<n)&&(src[j]!='"')){if(src[j]=='\\')j++;j++;}
            out.push_back({line,src.mid(i+1,j-i-1)});
            i=j+1;
            continue;
        }
        i++;
    }
    return out;
}

//(every string literal of DIR's .cpp and .h files that breaks the rule,
//"file:line: why"; COUNT: how many literals were read)
inline QStringList check_sources(const QString &dir,int *count=nullptr)
{
    QStringList bad;
    int read=0;
    const QStringList files=QDir(dir).entryList({"*.cpp","*.h"},QDir::Files,QDir::Name);
    for(const QString &f:files)
    {
        QFile file(QDir(dir).filePath(f));
        if(!file.open(QIODevice::ReadOnly))continue;
        const QString src=QString::fromUtf8(file.readAll());
        for(const auto &l:literals(src))
        {
            read++;
            //(its escapes as shown: "few cm.\nITRF2014" has the unit after a line break)
            QString t=l.second;
            t.replace("\\n","\n").replace("\\t","\t");
            const QString why=breaks(t);
            if(!why.isEmpty())bad<<QString("%1:%2: %3").arg(f).arg(l.first).arg(why);
        }
    }
    if(count)*count=read;
    return bad;
}

}

#endif
