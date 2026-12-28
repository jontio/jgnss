#ifndef GNSS_GUI_CARDS_H
#define GNSS_GUI_CARDS_H

//Cards over a tab: "Get started" (Help, Get started: over the Sky tab, or
//the Map tab) and "Getting a fix" (fixprogress.h). A card's look (the window's base
//colour, a border, round corners: it reads over the dark sky in a light
//or a dark theme), the step icons, and OverlayPlacer, which keeps a card in
//the middle of the widget under it, or in its top left corner, as that's
//resized.

#include "fixprogress.h"
#include "receiversettings.h"

#include <QFrame>
#include <QObject>
#include <QPixmap>
#include <QPointer>
#include <QStringList>

#include <functional>

class QLabel;
class QPushButton;
class GetStartedCard;
class OverlayPlacer;

namespace cards {
//(the card's look, on a QFrame)
void style(QFrame *f);
//(a step's icon: 0 waiting, 1 under way, 2 done, 3 a problem, 4 off: FixStage's states)
QPixmap state_icon(int state,int size=16);
//(a small grey note's font and colour)
void make_note(QLabel *l);
//a receiver that stopped before it got going: what it printed, why in a
//line when that can be told (starthelp.h), and Open Settings › the page
//that puts it right, Show the Log, Close. Not waited for (a picture taken
//unattended has it)
void show_start_failure(QWidget *parent,const QStringList &printed,const QString &input,
                        std::function<void(int page)> open_page,std::function<void()> show_log);
}

//the Sky tab's two cards and when each shows (MainWindow tells it what the
//link does): Get started only when the user asks for it (Help, Get
//started), never by itself, not even at the very first start (the user,
//9 Dec); shown, it goes with the user between the Sky and Map tabs
//(set_start_host), until Hide or a receiver connects. And Getting a fix
//while a connected receiver gets there: in the middle of the sky until
//there's a position, then its corner, 20 s more once everything that
//applies is done, then only for half a minute after a click on the status
//bar; closed, until the receiver starts again. Not at all for a receiver
//joined that had already got there
class SkyCards:public QObject
{
    Q_OBJECT
public:
    explicit SkyCards(QWidget *host,QObject *parent=nullptr);
    void set_connected(bool c);
    //(a receiver started from here is running, connected or not yet: not
    //"nothing runs")
    void set_started_here(bool r);
    void snapshot(const Snapshot &s);
    //(the settings saved: Get started's words again)
    void settings_changed();
    //(Help, Get started)
    void show_get_started();
    //(the widget Get started is over: the Sky tab's plot, or the Map tab's
    //map, whichever tab is shown)
    void set_start_host(QWidget *host);
    QWidget *start_host() const;
    //(a click on the status bar: Getting a fix; never Get started)
    void status_clicked();
    //(View, Getting a fix: shown until closed; it never comes up by itself,
    //the user 9 Dec: "I don't like it how it shows this pop-up thing when I
    //turn the thing on")
    void show_fix();
    //(the tests': the waits, ms)
    int done_tail_ms=20000,on_click_ms=30000;
    GetStartedCard *get_started() const {return start;}
    FixProgressPanel *progress() const {return fix;}
    const FixStages &stages() const {return steps;}
    //(the cards as they should be now; each second too)
    void update();
signals:
    void settings_requested(int page);
    void start_requested();
    void connect_requested();
    void note(const QString &text);
private:
    GetStartedCard *start=nullptr;
    FixProgressPanel *fix=nullptr;
    OverlayPlacer *start_place=nullptr,*fix_place=nullptr;
    FixStages steps;
    bool connected=false,have_snapshot=false,start_forced=false,started_here=false;
    bool fix_closed=false,fix_done_once=false,fix_seen_going=false,fix_forced=false;
    qint64 fix_complete_ms=0,fix_shown_until=0;
    void restart_fix();
};

//a card kept over HOST: in its middle, or its top left corner, at most
//MAX_W wide (less in a narrow window), as tall as it asks
class OverlayPlacer:public QObject
{
public:
    enum Where {Middle,TopLeft};
    OverlayPlacer(QWidget *card,QWidget *host,int max_w);
    void set_where(Where w);
    //(another widget to be over: the card moved onto it)
    void set_host(QWidget *h);
    QWidget *host_widget() const {return host;}
    void place();
protected:
    bool eventFilter(QObject *o,QEvent *e) override;
private:
    QPointer<QWidget> card,host;
    int max_w;
    Where where=Middle;
};

//"Get started", asked for with Help, Get started: the input chosen (and
//its antenna power), the corrections (LINZ's login), Start, or connect to
//one running elsewhere; what stops a start, with the page that puts it
//right. Hidden once a receiver runs; Hide puts it away until Help, Get
//started
namespace getstarted {
//"An SDRplay RSP · antenna power (bias-T) off"; WARN: something to look at
//(no port, no file, the antenna unpowered)
QString input_text(const ReceiverSettings &s,bool *warn=nullptr);
//"Off: RTK is optional", "LINZ PositioNZ-RT · AUCK00NZL0 · as me"; WARN: a
//caster with no mount point, or LINZ's with no login. Never the password
QString corrections_text(const ReceiverSettings &s,bool *warn=nullptr);
//(LINZ's PositioNZ-RT: the host, empty for its default)
bool is_linz(const QString &host);
}

class GetStartedCard:public QFrame
{
    Q_OBJECT
public:
    explicit GetStartedCard(QWidget *parent=nullptr);
    //(the settings as they are now)
    void refresh();
signals:
    void settings_requested(int page);
    void start_requested();
    void connect_requested();
    void hide_requested();
private:
    QLabel *input,*corrections,*problem;
    QPushButton *start;
};

#endif
