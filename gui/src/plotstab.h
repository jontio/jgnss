#ifndef GNSS_GUI_PLOTSTAB_H
#define GNSS_GUI_PLOTSTAB_H

//The Plots tab: the fixes and what goes into them over time. East, north
//and up against the median of the fixes (or the reference survey point), the satellites used,
//the DOPs, every satellite's C/N0 and the receiver's clock drift, one over
//the other on the same time axis, with a cursor that reads them all off.
//With RTK: its positions while it's solving (fixed ones bold, the rest
//faint, against the median of the fixed ones), its ratio test and the
//corrections' age.
//
//Kept as it comes: each series gets its point each second (and loses the
//oldest past a day), with the lowest and highest of every 10 s and every
//minute kept beside the points as they come. A plot draws the points, or at
//long spans those (a day's plot is 1440 minutes, not 86400 points), and is
//drawn again when it has moved by a pixel: so a second costs about the same
//at a day as at 15 minutes.

#include "snapshot.h"

#include <QMap>
#include <QPixmap>
#include <QVector>
#include <QWidget>
#include <memory>

class QCheckBox;
class QComboBox;
class QLabel;

//a series kept as it comes: its points, x going up (a NaN y, or a gap of
//more than 5.5 s, breaks the line), and the range of every 10 s and every
//minute of them (whole multiples of those), each a bucket
class Trace
{
public:
    struct Bucket
    {
        double lo=qInf(),hi=-qInf();//the finite y's lowest and highest
        float xf=-1,xl=-1;          //the first and last finite x, after the bucket's start (-1: none)
        bool nan_first=false;       //a NaN before the first finite y (or NaNs alone)
        bool nan_last=false;        //a NaN after the last finite y
        bool any() const {return xf>=0;}
    };
    struct Level
    {
        double width=0;   //its buckets' (s)
        qint64 base=0;    //the first bucket's number (x/width)
        QVector<Bucket> b;
    };
    static constexpr int levels=2;
    Trace();
    //(x after the last one's)
    void add(double x,double y);
    void drop_before(double x);
    //(UTC known now: every x moved on so far)
    void shift_x(double dx);
    void clear();
    bool isEmpty() const {return pts.isEmpty();}
    const QVector<QPointF> &points() const {return pts;}
    const Level &level(int i) const {return lv[i];}
    //the highest finite y with x in [a, b], NaN if none (by the minutes)
    double max_in(double a,double b) const;
private:
    QVector<QPointF> pts;
    Level lv[levels];
    qsizetype finite_n=0;//(the finite points kept: a NaN before any breaks nothing, and isn't kept)
    void aggregate(double x,double y);
    void rebuild();
};

//a plot of some series against time
class TimePlot:public QWidget
{
    Q_OBJECT
public:
    struct Series
    {
        QString name;
        QColor colour;
        //its points (none: nothing to draw, only its legend), drawn as
        //(y-off)*scale: a position kept as latitude, longitude and height
        //is drawn as metres from the reference, which can move
        std::shared_ptr<const Trace> trace;
        bool thin=false;       //drawn faintly, no legend or readout (each satellite's C/N0)
        double off=0,scale=1;
    };
    TimePlot(const QString &title,const QString &unit,int decimals,QWidget *parent=nullptr);
    //(the series are drawn from their traces as they are when the plot is
    //painted: drawn again by set_series or set_x_range)
    void set_series(const QVector<Series> &s);
    void set_x_range(double x0,double x1);
    //x is UTC (seconds since 1970) if utc, else seconds of signal
    void set_utc(bool utc) {x_utc=utc;base=QPixmap();}
    void set_cursor(double x);//NaN for none
    //y: from zero (counts, DOPs), and whether to scale to most of the
    //points rather than all of them (an outlier doesn't squash the rest)
    void set_scaling(bool from_zero,bool robust) {zero=from_zero;robust_scale=robust;base=QPixmap();}
    void set_note(const QString &n) {note=n;base=QPixmap();update();}
    //(the plot's width in pixels: a pixel's time is the span over it)
    double plot_width() const {return plot_rect().width();}
    QSize sizeHint() const override {return QSize(800,190);}
    QSize minimumSizeHint() const override {return QSize(300,140);}
signals:
    void hovered(double x);//NaN when the mouse leaves
protected:
    void paintEvent(QPaintEvent *) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void leaveEvent(QEvent *) override;
    void resizeEvent(QResizeEvent *) override {base=QPixmap();}
    void changeEvent(QEvent *) override {base=QPixmap();update();}
private:
    //everything but the cursor, drawn again only when something changes, so
    //moving the mouse over a day of points is quick
    QPixmap base;
    void draw_base(QPainter &p);
    QString title,unit,note;
    int decimals;
    QVector<Series> series;
    double x0=0,x1=1,cursor=qQNaN();
    bool x_utc=false,zero=false,robust_scale=false;
    QRectF plot_rect() const;
};

class PlotsTab:public QWidget
{
    Q_OBJECT
public:
    explicit PlotsTab(QWidget *parent=nullptr);
    void update_from(const Snapshot &s);
    //the reference: the survey point the fixes are compared with, put in the
    //map's datum (mapdatum.h) as the positions are; H_ELL its height above
    //the ellipsoid there, when it has one
    //(POLE: the antenna's height above the reference's mark, Settings,
    //Survey's: taken off the fixes' heights when they're compared with it)
    void set_reference(bool have,double lat,double lon,double h_msl,const QString &name,double h_ell=qQNaN(),double pole=0);
    void clear();
    //the RTK tab's own two plots, its position and its ratio test: drawn
    //with this tab's, the same series over the same time
    void also_on(TimePlot *p,TimePlot *ratio);
    //(they've been shown: drawn again if anything came while they weren't)
    void catch_up();
private:
    struct Sample
    {
        double x=0;            //UTC seconds since 1970, else seconds of signal
        bool fix=false;
        //(in the map's datum, each from its own as it came: the shift that
        //took it there kept, and its own datum and time, to put it in
        //another when the datum changes)
        double lat=0,lon=0,h=0;//h above sea level
        double h_ell=qQNaN();  //(above the ellipsoid)
        double s_lat=0,s_lon=0,s_h=0;
        int frame=0;
        double mjd=qQNaN();
        bool in_datum=false;   //(put in the map's: else as measured, said)
        double hdop=0,vdop=0;
        int used[4]={0,0,0,0}; //G E C J
        double drift_ppm=0;
        //RTK (the position is its while it's solving): 1 none, 2 code
        //only, 4 fixed, 5 float; its ratio and the corrections' age
        int mode=1;
        double ratio=qQNaN(),age=qQNaN();
    };
    //(the positions put in the map's datum again: it changed)
    void reconvert();
    QVector<Sample> samples;
    //the series, kept as the samples come (each shared with the plots
    //drawing it). Positions as latitude, longitude and heights in the map's
    //datum, the RTK fixed ones apart from the rest (each with NaN where the
    //other has one), so neither the reference nor which are bold changes them
    using TraceP=std::shared_ptr<Trace>;
    struct PosTraces
    {
        TraceP lat,lon,h,h_ell;
    };
    PosTraces pos_fixed,pos_other;
    TraceP hdop_t,vdop_t,drift_t,total_t,ratio_t,age_t;
    TraceP used_t[4],mean_t[4];//(each system's satellites used, and its C/N0's mean)
    QMap<QString,TraceP> cn0;  //each satellite's C/N0
    int n_fixed=0;             //(the samples kept that are RTK fixed)
    QVector<TraceP> all_traces() const;
    void add_traces(const Sample &a);
    void add_position(const Sample &a);
    void clear_data();
    //(the last so long; or, while there's less than that, all of it, at least a minute)
    void window(double &x0,double &x1) const;
    double drawn_x0=0,drawn_x1=0;//(the plots' time when they were last drawn)
    bool drawn=false;
    bool x_utc=false;
    bool have_pin=false;
    double pin_lat=0,pin_lon=0,pin_h=qQNaN(),pin_h_ell=qQNaN();
    QString pin_name;
    double pin_pole=0;
    QComboBox *span,*against;
    bool want_pin=false;//(the user's choice: against the reference, when there's one)
    QCheckBox *pause;
    QLabel *ref_label;
    TimePlot *pos,*sats,*dop,*sig,*clock,*rtk_ratio,*rtk_age;
    TimePlot *pos2=nullptr,*ratio2=nullptr;//(also_on)
    bool shown() const;                     //(this tab or the RTK tab's plots)
    bool rtk_seen=false;
    int since_draw=0;
    void redraw();
    //(shown: drawn then, as it isn't while hidden)
    void showEvent(QShowEvent *e) override;
};

#endif
