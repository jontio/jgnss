#ifndef GNSS_GUI_FIXPROGRESS_H
#define GNSS_GUI_FIXPROGRESS_H

//"Getting a fix": the steps from the receiver's start to its first position
//and, with corrections, to RTK's fix, as they happen: searching the sky,
//the satellites found, their ephemerides, the first position, RTK's float
//and RTK's fix. Worked out from the snapshots the receiver sends
//(PROTOCOL.md) and nothing else: each step is what the snapshot says now,
//with the time it first came this run. A cold start shows dashes and an
//empty sky for a minute or two; this says which step it's on and what it's
//waiting for. FixStages is the logic (no display: gnss_gui_ux_tests);
//FixProgressPanel shows it, as a card over the Sky tab's plot.

#include "snapshot.h"

#include <QFrame>
#include <QVector>

class QGridLayout;
class QLabel;

struct FixStage
{
    enum State {Waiting,Active,Done,Problem,Off};
    QString key;                //search, sats, eph, position, float, fixed
    QString title;
    State state=Waiting;
    QString detail;             //(plain words)
    double at=qQNaN();          //(seconds of signal it first came this run; NaN: not yet, or before this GUI saw the receiver)
    int page=-1;                //(the Settings window's page that turns it on or puts it right; -1 none)
};

class FixStages
{
public:
    enum {Search,Sats,Eph,Position,Float,Fixed,N};
    FixStages();
    //(each snapshot; one from a receiver started again (its time back to
    //the start) starts the steps again)
    void update(const Snapshot &s);
    void reset();
    bool started() const {return have;}
    const QVector<FixStage> &stages() const {return list;}
    //the first step that applies and isn't done now (-1: they all are)
    int current() const;
    bool complete() const {return have&&(current()<0);}
    //(a position now: the panel moves off the middle of the sky)
    bool has_position() const {return position_now;}
    //(seconds of signal since the receiver started)
    double elapsed() const {return t_now;}
    //"Getting a fix: searching the sky", "RTK fixed 1 min 05 s in", ...
    QString headline() const;
    //"47 s", "1 min 12 s", "1 h 05 min"
    static QString clock(double s);
    //a chance as odds: "1 in 320", "1 in 1,000", "under 1 in a million"
    static QString odds(double p);
    //the RTK's fixing test now, in words: the SDR's ratio and what it
    //needs; an LC29H's own test, the chance its best candidate is wrong
    //against the most it fixes at (receivers since 7 December), or what it
    //goes by when the receiver doesn't say; MODULE: the input's a module
    //(an LC29H). SHORT: for a narrow row, the RTK tab's
    static QString test_words(const RtkInfo &r,bool module,bool short_form=false);
private:
    QVector<FixStage> list;
    bool have=false,position_now=false,had_position=false;
    bool far_now=false;         //(RTK float only now: the base too far to fix against, RtkInfo::too_far)
    double t_now=0;
    double first[N];            //(when each step first came this run)
    double float_since=qQNaN(); //(when RTK last went float from something else)
    double position_lost=qQNaN();//(when the position last went)
    bool seen_before[N];        //(done already in the first snapshot seen: when it came isn't known)
};

//the steps as a card: a title with the time since the start, a line each
//(an icon, its name, what it's doing or waiting for, when it came), a
//Settings link on a step that has one (a caster that refuses the login, RTK
//off), and a close button
class FixProgressPanel:public QFrame
{
    Q_OBJECT
public:
    explicit FixProgressPanel(QWidget *parent=nullptr);
    void show_stages(const FixStages &st);
signals:
    void settings_requested(int page);
    void close_requested();
private:
    QLabel *title,*clock;
    struct Row
    {
        QLabel *icon,*name,*detail,*at;
    };
    QVector<Row> rows;
    QGridLayout *grid;
};

#endif
