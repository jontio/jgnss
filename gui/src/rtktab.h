#ifndef GNSS_GUI_RTKTAB_H
#define GNSS_GUI_RTKTAB_H

//The RTK tab: what the Map tab's side panel says, bigger and set out for
//reading at a glance in the field. RTK's mode, ratio and satellites, where
//the antenna is (RTK's position while it's solving), the antenna from the
//base, the base and its caster, this run's fixes, and the fixed positions'
//median and spread (and against the reference survey point). Without corrections it says RTK is off
//and how to turn it on, and nothing else.

#include "maptab.h"
#include "points.h"
#include "snapshot.h"

#include <QHash>
#include <QVector>
#include <QWidget>

class QGridLayout;
class QGroupBox;
class QLabel;
class QScrollArea;
class QSplitter;
class TimePlot;

class RtkTab:public QWidget
{
    Q_OBJECT
public:
    explicit RtkTab(QWidget *parent=nullptr);
    void update_from(const Snapshot &s);
    void set_stats(const TrackStats &st);
    //(the base antenna's calibration isn't applied, the receiver without
    //the IGS antenna file (antexfetch.h): HTML, its own line breaks, shown in
    //red under the mode; empty: none)
    void set_antex_warning(const QString &html);
    //(its position and its ratio test over time: the Plots tab draws them,
    //PlotsTab::also_on)
    TimePlot *position_plot() const {return plot_pos;}
    TimePlot *ratio_plot() const {return plot_ratio;}
signals:
    void open_corrections();
    //(come into view: its plots may have been left behind)
    void shown();
protected:
    void showEvent(QShowEvent *e) override;
    void resizeEvent(QResizeEvent *e) override;
private:
    //(time to fix: the snapshot's time last, when the fix was last lost (NaN:
    //never: from the start), the last time to fix, and whether it was a fix
    //again; fixed at the last snapshot)
    double ttf_last_t=qQNaN(),ttf_since=qQNaN(),ttf=qQNaN();
    bool ttf_again=false,ttf_was_fixed=false;

    QLabel *mode,*mode_note,*antex_note=nullptr;
    //(this receiver's own NTRIP caster, when it has one: each mountpoint's
    //clients, the relay's among them; shown with RTK on or off)
    QLabel *caster_note=nullptr;
    QGroupBox *g_solution,*g_from_base,*g_base,*g_run,*g_stats,*g_ext;
    QHash<QString,QLabel*> v;  //each value, by its name
    QWidget *off_box,*on_box;
    QSplitter *split;
    int side_w=0;//(the numbers' side as wide as they've needed; -1: as the user left it)
    void fit_side();
    TimePlot *plot_pos,*plot_ratio;
    QScrollArea *scroll;
    QGridLayout *grid;
    QVector<QGroupBox*> left,right;
    int columns=2;
    QLabel *value(const QString &key);
    void set(const QString &key,const QString &text,const QString &tip=QString());
    //two columns of boxes when they fit side by side, else one (the values
    //don't wrap, so nothing's ever cut off: they'd scroll sideways first)
    void arrange();
};

#endif
