#include "logview.h"
#include "look.h"
#include "timeshown.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollBar>
#include <QTextCharFormat>
#include <QTextCursor>
#include <QTextDocument>
#include <QTime>
#include <QTimer>
#include <QVBoxLayout>
#include <cmath>

LogView::LogView(QWidget *parent):QWidget(parent)
{
    QVBoxLayout *l=new QVBoxLayout(this);
    QHBoxLayout *top=new QHBoxLayout();
    top->addWidget(new QLabel("Show lines with:",this));
    filter=new QLineEdit(this);
    filter->setPlaceholderText("anything (e.g. G07, ephemeris, outlier)");
    filter->setClearButtonEnabled(true);
    filter_timer=new QTimer(this);
    filter_timer->setSingleShot(true);
    filter_timer->setInterval(250);
    connect(filter_timer,&QTimer::timeout,this,&LogView::refill);
    connect(filter,&QLineEdit::textChanged,this,[this]{filter_timer->start();});
    top->addWidget(filter,1);
    follow=new QCheckBox("Follow",this);
    follow->setChecked(true);
    follow->setToolTip("keep the newest line in view");
    top->addWidget(follow);
    QPushButton *clear=new QPushButton(look::icon("edit-clear-history"),"Clear",this);
    connect(clear,&QPushButton::clicked,this,[this]
    {
        lines.clear();
        text->clear();
        refilling=false;
        refill_gen++;
    });
    top->addWidget(clear);
    l->addLayout(top);
    text=new QPlainTextEdit(this);
    text->setReadOnly(true);
    text->setMaximumBlockCount(20000);
    text->setFont(QFont("monospace"));
    l->addWidget(text);
}

static QString colour_of(const QString &s)
{
    const QString t=s.toLower();
    if(t.contains("error")||t.contains("failed")||t.contains("lost samples")||t.contains("overload"))return "#c62828";
    if(t.contains("outlier")||t.contains("unlocked")||t.contains("couldn't")||t.contains("dropping")||t.contains("lost ")||t.contains("warning:"))return "#ef6c00";
    if(t.contains("ephemeris")||t.contains("almanac")||t.contains("first fix")||t.contains("ionosphere")||t.contains("utc"))return "#2e7d32";
    if(t.contains("search found")||t.contains("tracking "))return "#1565c0";
    return QString();
}

bool LogView::busy() const
{
    return refilling||filter_timer->isActive();
}

bool LogView::passes(const Line &l) const
{
    return shown_filter.isEmpty()||l.s.contains(shown_filter,Qt::CaseInsensitive);
}

//(the seconds of signal: the GUI's own lines have none)
static QString time_of(double t)
{
    return std::isfinite(t)?QString("%1").arg(t,7,'f',1):QString(7,' ');
}

//(a line at C, the document's end, for the filter's refill: the time grey,
//the text in its colour, as append's HTML has them; plain text with
//formats, no HTML to parse)
void LogView::put(QTextCursor &c,const Line &l)
{
    if(!text->document()->isEmpty())c.insertBlock();
    QTextCharFormat tf;
    tf.setForeground(QColor(0x88,0x88,0x88));
    c.insertText(time_of(l.t)+" ",tf);
    QTextCharFormat sf;
    const QString col=colour_of(l.s);
    if(!col.isEmpty())sf.setForeground(QColor(col));
    c.insertText(l.s,sf);
}

void LogView::scroll_to_end()
{
    if(follow->isChecked())text->verticalScrollBar()->setValue(text->verticalScrollBar()->maximum());
}

//(a line as it comes: through the edit's own append, which keeps the view
//still while the oldest of its 20,000 lines go and Follow is off)
void LogView::append(const Line &l)
{
    if(!passes(l))return;
    const QString c=colour_of(l.s);
    //(the time's spaces kept, not the tag's: replacing every space made
    //"<span&nbsp;style=...>", which isn't a tag, and the time wasn't grey)
    QString html=QString("<span style='color:#888'>%1</span>&nbsp;").arg(time_of(l.t).replace(" ","&nbsp;"));
    html+=c.isEmpty()?l.s.toHtmlEscaped():QString("<span style='color:%1'>%2</span>").arg(c,l.s.toHtmlEscaped());
    text->appendHtml(html);
    scroll_to_end();
}

QStringList LogView::tail(int n) const
{
    QStringList v;
    for(int i=qMax(0,(int)lines.size()-n);i<lines.size();i++)v<<time_of(lines[i].t)+" "+lines[i].s;
    return v;
}

void LogView::add(double t,const QString &s)
{
    lines.push_back({t,s,next_seq++});
    if(lines.size()>20000)lines.remove(0,lines.size()-20000);
    //(while the filter's lines are being put in, a new one waits its turn
    //there, after them)
    if(!refilling)append(lines.back());
}

void LogView::note(const QString &s)
{
    //(its time as the times are shown, UTC, local time in brackets after it
    //if chosen: "[jgnss 08:30:05 UTC]", "[jgnss 08:30:05 UTC (21:30:05
    //NZDT)]")
    add(qQNaN(),"[JGNSS "+TimeShown::time(QDateTime::currentDateTimeUtc())+"] "+s);
}

void LogView::refill()
{
    shown_filter=filter->text();
    text->clear();
    refilling=true;
    refill_seq=lines.isEmpty()?next_seq:lines.front().seq;
    refill_chunk(++refill_gen);
}

//(a thousand lines of the filter's at most, then the rest after the window's
//other work; a newer filter, or Clear, ends this one)
void LogView::refill_chunk(int gen)
{
    if(!refilling||(gen!=refill_gen))return;
    int i=lines.isEmpty()?0:(int)qMax<qint64>(0,refill_seq-lines.front().seq);
    QTextCursor c(text->document());
    c.movePosition(QTextCursor::End);
    c.beginEditBlock();
    for(int n=0;(i<lines.size())&&(n<1000);i++)
    {
        if(!passes(lines[i]))continue;
        put(c,lines[i]);
        n++;
    }
    c.endEditBlock();
    if(i<lines.size())
    {
        refill_seq=lines[i].seq;
        QTimer::singleShot(0,this,[this,gen]{refill_chunk(gen);});
        return;
    }
    refill_seq=next_seq;
    refilling=false;
    scroll_to_end();
}
