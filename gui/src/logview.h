#ifndef GNSS_GUI_LOGVIEW_H
#define GNSS_GUI_LOGVIEW_H

//The Log tab: what the receiver prints, coloured by what it's about
//(nav data decoded green, warnings orange, failures red), with a filter.

#include <QCheckBox>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QWidget>

class QTextCursor;
class QTimer;

class LogView:public QWidget
{
    Q_OBJECT
public:
    explicit LogView(QWidget *parent=nullptr);
    void add(double t,const QString &text);
    void note(const QString &text);//the GUI's own messages
    //(a filter typed and not yet shown in full: for the tests' timings)
    bool busy() const;
    //(the last N lines kept, oldest first, as shown: the seconds of signal,
    //then the text; the filter doesn't matter. The diagnostic report's)
    QStringList tail(int n) const;
private:
    QPlainTextEdit *text;
    QLineEdit *filter;
    QCheckBox *follow;
    struct Line
    {
        double t;
        QString s;
        qint64 seq;   //(its number since the start: the lines kept shift)
    };
    QVector<Line> lines;
    qint64 next_seq=0;
    //(the filter: applied 250 ms after the last keystroke, its lines then
    //put in a chunk at a time between the window's other work, so typing
    //never waits for 20,000 of them. Until 7 Dec each keystroke put every
    //line in again, one by one, as HTML, scrolling after each: 7 to 9 s)
    QTimer *filter_timer=nullptr;
    QString shown_filter;
    bool refilling=false;
    int refill_gen=0;
    qint64 refill_seq=0;   //(the next line the refill looks at)
    void refill();
    void refill_chunk(int gen);
    bool passes(const Line &l) const;
    void put(QTextCursor &c,const Line &l);
    void append(const Line &l);
    void scroll_to_end();
};

#endif
