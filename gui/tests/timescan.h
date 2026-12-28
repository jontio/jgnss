#ifndef GNSS_GUI_TESTS_TIMESCAN_H
#define GNSS_GUI_TESTS_TIMESCAN_H

//The rule for the times the GUI shows (the user, 9 Dec 2026): "UTC is the
//standard"; "any local time should be in brackets". A scanner over a filled
//screen's visible words: every clock time ("13:28", "08:30:05") is
//followed by "UTC" (a span "08:17–18:41 UTC" too), unless it is inside the
//brackets that follow a UTC time, "(02:28 NZDT)"; and a local zone's name
//(NZDT, NZST, an offset like UTC+13) appears only inside such brackets.
//Dates too ("Dates count too", the review of 9 Dec 2026): a day "6 Dec
//2026", "Sun 6 Dec", is followed by UTC, after its time or as a span's
//end ("6 Dec 2026 13:28 UTC", "2 Dec 2026 to 3 Dec 2026 UTC"), unless it's
//in such brackets; a software's history ("before 8 Dec 2026", "released
//1 Jul 2018", "studied 8 Dec 2026") isn't a time. Labels, buttons, group titles, tab titles,
//list, table and tree items, text boxes, line edits, combo boxes' items,
//window titles and every tooltip are read (HTML as its text). What's
//painted (the plots' axes, the map's notes) and menus aren't: those are
//looked at in the screenshots.

#include <QAbstractButton>
#include <QComboBox>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPair>
#include <QPlainTextEdit>
#include <QRegularExpression>
#include <QStringList>
#include <QTabWidget>
#include <QTableWidget>
#include <QTextEdit>
#include <QTreeWidget>
#include <QVector>
#include <QWidget>

namespace timescan {

//(a text as shown: HTML's tags gone, its entities as characters)
inline QString plain(const QString &t)
{
    QString s=t;
    if(s.contains('<')&&s.contains('>'))
    {
        static const QRegularExpression br("<br\\s*/?>",QRegularExpression::CaseInsensitiveOption);
        s.replace(br,"\n");
        static const QRegularExpression tag("<[^>]*>");
        s.remove(tag);
    }
    //(the spaces that hold a phrase together (phrasewrap.h) read as spaces)
    s.replace(QChar(0x00A0),' ').remove(QChar(0x2060));
    s.replace("&nbsp;"," ").replace("&amp;","&").replace("&lt;","<").replace("&gt;",">").replace("&mdash;",
              QString::fromUtf8("—")).replace("&quot;","\"");
    return s;
}

//(the brackets that follow a UTC time: "13:28 UTC (02:28 NZDT)", the
//bracket's span; local time may be shown only there)
inline QVector<QPair<int,int>> local_brackets(const QString &s)
{
    QVector<QPair<int,int>> v;
    static const QRegularExpression open("UTC\\s*\\(");
    auto i=open.globalMatch(s);
    while(i.hasNext())
    {
        const QRegularExpressionMatch m=i.next();
        const int from=m.capturedEnd()-1;
        int depth=0,to=-1;
        for(int k=from;k<s.size();k++)
        {
            if(s[k]=='(')depth++;
            else if(s[k]==')'&&(--depth==0)){to=k;break;}
        }
        v.push_back({from,(to<0)?(int)s.size():to});
    }
    return v;
}

inline bool inside(const QVector<QPair<int,int>> &spans,int at)
{
    for(const auto &p:spans)if((at>p.first)&&(at<p.second))return true;
    return false;
}

//(why T breaks the rule, empty when it doesn't. ZONES: the local zone's
//names the screen could show, "NZDT", "NZST", "UTC+13")
inline QString breaks(const QString &text,const QStringList &zones)
{
    const QString s=plain(text);
    const QVector<QPair<int,int>> spans=local_brackets(s);
    //(a date's words and a time's, for what may follow one: "6 Dec 2026",
    //"Sun 6 Dec"; "13:28", "13:28:05")
    static const QString one=QString("(?:(?:Mon|Tue|Wed|Thu|Fri|Sat|Sun) )?\\d{1,2} "
                                     "(?:Jan|Feb|Mar|Apr|May|Jun|Jul|Aug|Sep|Oct|Nov|Dec)(?: \\d{4})?");
    static const QString tm=QString("\\d{1,2}:\\d{2}(?::\\d{2})?");
    //(a clock time: not a part of a longer number, an ISO time ("T21:30:05Z":
    //UTC by its Z), an offset ("UTC+5:45") or a host's port)
    static const QRegularExpression clock("(?<![\\w:+\\-.])(\\d{1,2}):(\\d{2})(?::\\d{2})?(?![\\w:.])");
    auto i=clock.globalMatch(s);
    while(i.hasNext())
    {
        const QRegularExpressionMatch m=i.next();
        if((m.captured(1).toInt()>23)||(m.captured(2).toInt()>59))continue;
        if(inside(spans,m.capturedStart()))continue;
        //(followed by UTC: "13:28 UTC", or a span "08:17–18:41 UTC", one
        //across a midnight "23:59 – 6 Dec 23:59 UTC")
        static const QRegularExpression utc_after(QString::fromUtf8("^(?:\\s*[–-]\\s*(?:")+one+"\\s+)?"+tm+")?\\s+UTC\\b");
        if(utc_after.match(s.mid(m.capturedEnd())).hasMatch())continue;
        return QString("the time \"%1\" isn't followed by UTC").arg(m.captured(0));
    }
    //(a date: "6 Dec 2026", "Sun 6 Dec", "7 Dec"; followed by UTC, after
    //its time ("6 Dec 2026 13:28 UTC", "7 Dec 08:17–18:41 UTC", "5 Dec
    //23:59 – 6 Dec 23:59 UTC") or as a span's start ("2 Dec 2026 to 3 Dec
    //2026 UTC"); not a software's history ("from before 8 Dec 2026",
    //"released 1 Jul 2018"))
    {
        static const QRegularExpression date("(?<![\\w:.])"+one+"(?![\\w])");
        static const QRegularExpression utc_after_date(QString::fromUtf8("^(?:\\s*(?:to|–|-)\\s*")+one+")?"+
            "(?:\\s+"+tm+QString::fromUtf8("(?:\\s*[–-]\\s*(?:")+one+"\\s+)?"+tm+")?)?\\s+UTC\\b");
        static const QRegularExpression history("(?:before|released|studied)\\s+$");
        auto k=date.globalMatch(s);
        while(k.hasNext())
        {
            const QRegularExpressionMatch m=k.next();
            if(inside(spans,m.capturedStart()))continue;
            if(utc_after_date.match(s.mid(m.capturedEnd())).hasMatch())continue;
            if(history.match(s.left(m.capturedStart())).hasMatch())continue;
            return QString("the date \"%1\" isn't followed by UTC").arg(m.captured(0));
        }
    }
    for(const QString &z:zones)
    {
        if(z.isEmpty())continue;
        const QRegularExpression zr("(?<![\\w+])"+QRegularExpression::escape(z)+"(?![\\w+:])");
        auto j=zr.globalMatch(s);
        while(j.hasNext())
        {
            const QRegularExpressionMatch m=j.next();
            if(!inside(spans,m.capturedStart()))
                return QString("the local zone \"%1\" is outside the brackets after a UTC time").arg(z);
        }
    }
    return QString();
}

//(every text of ROOT's widgets, with where it is)
inline QStringList texts(QWidget *root)
{
    QStringList v;
    auto add=[&v](const QObject *o,const QString &what,const QString &t)
    {
        if(!t.trimmed().isEmpty())v<<(o->objectName().isEmpty()?QString(o->metaObject()->className()):o->objectName())+
                                      " "+what+": "+t;
    };
    QList<QWidget*> all=root->findChildren<QWidget*>();
    all.prepend(root);
    for(QWidget *w:all)
    {
        add(w,"tooltip",w->toolTip());
        if(w->isWindow())add(w,"window title",w->windowTitle());
        if(QLineEdit *e=qobject_cast<QLineEdit*>(w)){add(w,"text",e->text());add(w,"placeholder",e->placeholderText());}
        if(QLabel *l=qobject_cast<QLabel*>(w))add(w,"text",l->text());
        if(QAbstractButton *b=qobject_cast<QAbstractButton*>(w))add(w,"text",b->text());
        if(QGroupBox *g=qobject_cast<QGroupBox*>(w))add(w,"title",g->title());
        if(QTabWidget *t=qobject_cast<QTabWidget*>(w))
            for(int k=0;k<t->count();k++){add(w,"tab",t->tabText(k));add(w,"tab tooltip",t->tabToolTip(k));}
        if(QComboBox *c=qobject_cast<QComboBox*>(w))
            for(int k=0;k<c->count();k++)add(w,"item",c->itemText(k));
        if(QPlainTextEdit *e=qobject_cast<QPlainTextEdit*>(w))
            for(const QString &line:e->toPlainText().split('\n'))add(w,"line",line);
        if(QTextEdit *e=qobject_cast<QTextEdit*>(w))add(w,"text",e->toPlainText());
        if(QListWidget *l=qobject_cast<QListWidget*>(w))
            for(int k=0;k<l->count();k++){add(w,"item",l->item(k)->text());add(w,"item tooltip",l->item(k)->toolTip());}
        if(QTableWidget *t=qobject_cast<QTableWidget*>(w))
        {
            for(int c=0;c<t->columnCount();c++)
                if(QTableWidgetItem *h=t->horizontalHeaderItem(c)){add(w,"header",h->text());add(w,"header tooltip",h->toolTip());}
            for(int r=0;r<t->rowCount();r++)
                for(int c=0;c<t->columnCount();c++)
                    if(QTableWidgetItem *it=t->item(r,c)){add(w,"cell",it->text());add(w,"cell tooltip",it->toolTip());}
        }
        if(QTreeWidget *t=qobject_cast<QTreeWidget*>(w))
        {
            QList<QTreeWidgetItem*> items;
            for(int k=0;k<t->topLevelItemCount();k++)items<<t->topLevelItem(k);
            while(!items.isEmpty())
            {
                QTreeWidgetItem *it=items.takeFirst();
                for(int c=0;c<it->columnCount();c++){add(w,"item",it->text(c));add(w,"item tooltip",it->toolTip(c));}
                for(int k=0;k<it->childCount();k++)items<<it->child(k);
            }
        }
    }
    return v;
}

//(the texts of ROOT that break the rule, each with why; COUNT: how many
//texts were read, so a check can say the screen was filled)
inline QStringList check(QWidget *root,const QStringList &zones,int *count=nullptr)
{
    QStringList bad;
    const QStringList all=texts(root);
    if(count)*count=all.size();
    for(const QString &t:all)
    {
        const QString why=breaks(t,zones);
        if(!why.isEmpty())bad<<why+": "+t.left(300);
    }
    return bad;
}

}

#endif
