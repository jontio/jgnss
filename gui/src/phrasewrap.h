#ifndef GNSS_GUI_PHRASEWRAP_H
#define GNSS_GUI_PHRASEWRAP_H

//(lines that wrap only between whole phrases, for the PPP tab's lists. 10
//Dec 2026, the user on Windows: "wrapped things here are confusing eg
//"used" and "rapid" on different lines": a narrow Days column broke
//"18.1 h used" and "rapid due about 12 Dec UTC" in the middle. A line here
//breaks only after a separator, "·", ",", ";" or ":", or before a bracket;
//the spaces inside a phrase are non-breaking, and a hyphen, dash or slash
//inside one ("near-real-time", "08:17–18:41") doesn't break either. A
//phrase wider than the line would be cut short ("…") rather than split:
//the Days list is kept at least as wide as its widest phrase. The item's
//own text is unchanged: only what the list draws, and the height it
//measures, are glued)

#include <QChar>
#include <QFontMetrics>
#include <QString>
#include <QStringList>
#include <QStyleOptionViewItem>
#include <QStyledItemDelegate>

namespace phrasewrap {

//(whether the space at I of TEXT may break the line)
inline bool breakable_space(const QString &text,int i)
{
    //(never inside brackets, on this line: "rapid partly out (its clocks
    //not yet; checked 08:31 UTC)" broke after its ";" on 10 Dec, the
    //bracket's halves on two lines)
    int depth=0;
    for(int k=i-1;k>=0;k--)
    {
        if(text[k]=='\n')break;
        if(text[k]==')')depth--;
        else if(text[k]=='(')depth++;
    }
    if(depth>0)return false;
    const QChar prev=(i>0)?text[i-1]:QChar('\n');
    const QChar next=(i+1<text.size())?text[i+1]:QChar('\n');
    if((prev==QChar(0x00B7))||(prev==',')||(prev==';')||(prev==':'))return true;
    return next=='(';
}

//(TEXT as drawn: the spaces inside its phrases non-breaking, a word
//joiner after a hyphen, a dash or a slash inside one)
inline QString glue(const QString &text)
{
    QString out;
    out.reserve(text.size()+8);
    for(int i=0;i<text.size();i++)
    {
        const QChar c=text[i];
        if(c==' ')
        {
            out+=breakable_space(text,i)?QChar(' '):QChar(0x00A0);
            continue;
        }
        out+=c;
        const bool joins=(c=='-')||(c==QChar(0x2013))||(c==QChar(0x2014))||(c=='/');
        if(joins&&(i+1<text.size())&&(text[i+1]!=' ')&&(text[i+1]!='\n'))out+=QChar(0x2060);
    }
    return out;
}

//(the widest phrase of TEXT in FM: a list kept at least this wide (and its
//margins) never cuts one short)
inline int widest_phrase(const QString &text,const QFontMetrics &fm)
{
    int w=0;
    for(const QString &line:glue(text).split('\n'))
        for(const QString &p:line.split(' ',Qt::SkipEmptyParts))
            w=qMax(w,fm.horizontalAdvance(p));
    return w;
}

//(a list's items drawn glued: their size hints too, so a row is as tall as
//its lines wrap)
class Delegate:public QStyledItemDelegate
{
public:
    using QStyledItemDelegate::QStyledItemDelegate;
protected:
    void initStyleOption(QStyleOptionViewItem *o,const QModelIndex &index) const override
    {
        QStyledItemDelegate::initStyleOption(o,index);
        o->text=glue(o->text);
    }
};

}

#endif
