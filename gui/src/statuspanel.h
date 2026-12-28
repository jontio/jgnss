#ifndef GNSS_GUI_STATUSPANEL_H
#define GNSS_GUI_STATUSPANEL_H

//The bottom of the window, always there: lights (as JAERO's) for the
//receiver, the SDR's samples ("Samples", until 9 Dec "RF"), the fix and
//RTK's corrections ("RTK", until 9 Dec "NTRIP") (and NMEA over TCP's apps
//when it serves them), then the satellites
//used, the DOP, the position (in the default datum, as the map shows it),
//UTC and the time to the first fix.

#include "snapshot.h"

#include <QLabel>
#include <QWidget>

class Led:public QWidget
{
    Q_OBJECT
public:
    enum State {Off,Green,Yellow,Red};
    explicit Led(const QString &name,QWidget *parent=nullptr);
    void set_state(State s,const QString &tip);
    //(what's written beside the light, its name's place: a count with it,
    //"NMEA: 2"; empty: its name)
    void set_text(const QString &t);
    //(the light only, its name in its tooltip: a narrow window)
    void set_compact(bool c);
    //(its width, compact or not)
    int width_for(bool c) const;
    QSize sizeHint() const override;
protected:
    void paintEvent(QPaintEvent *) override;
private:
    QString name,text;
    State state=Off;
    bool compact=false;
    QString shown() const {return text.isEmpty()?name:text;}
};

class StatusPanel:public QWidget
{
    Q_OBJECT
public:
    explicit StatusPanel(QWidget *parent=nullptr);
    void set_connected(bool connected,const QString &where);
    void update_from(const Snapshot &s);
    //(the position and the time alone: the faster fix messages, --fix-rate)
    void update_position(const Snapshot &s);
    //the position as the status bar shows it: in the default datum
    //(Settings, Map), put there from its own as the map puts it (the
    //receiver's fix from WGS84 at its time, RTK's from its base's), labelled
    //"NZGD2000 (from WGS84 at 21:30:05)"; one that can't be (outside LINZ's
    //model, no model, a base's datum not known) as measured, said. Its
    //height above sea level in NZVD2016 or EGM96, named. TIP: the
    //coordinates as measured and how they were converted
    static QString position_text(const Snapshot &s,QString *tip=nullptr);
    //connected, and nothing from the receiver for this many seconds (0: it's
    //coming): the receiver's light yellow and the position marked old, so a
    //stalled receiver (its SDR gone quiet) isn't taken for a live one
    void set_quiet(double seconds,const QString &where);
    //(the base antenna's calibration isn't applied (antexfetch.h): said in
    //the RTK light's tooltip and RTK's position's; empty: none)
    void set_antex_warning(const QString &text);
protected:
    void resizeEvent(QResizeEvent *e) override;
private:
    Led *receiver,*rf,*fix,*ntrip;
    //(the receiver's NMEA over TCP, a phone's QField: shown only when it
    //serves it, with the apps connected)
    Led *apps;
    QLabel *sats,*dop,*position,*utc,*ttff;
    QWidget *sep_sats,*sep_dop,*sep_utc;
    //(a narrow window: what matters least left out, so nothing's drawn over
    //anything else)
    void arrange();
    qint64 last_lost=-1;
    bool quiet=false;
    QString antex_warning;
};

#endif
