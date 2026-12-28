#ifndef GNSS_GUI_SKYTAB_H
#define GNSS_GUI_SKYTAB_H

//The Sky tab: a north up plot of every satellite tracked, shaped by its
//system and coloured by its C/N0, its C/N0 as bars beside it, and what's
//known about the one clicked on.

#include "snapshot.h"

#include <QHash>
#include <QLabel>
#include <QWidget>

class SkyPlot:public QWidget
{
    Q_OBJECT
public:
    explicit SkyPlot(QWidget *parent=nullptr);
    void update_from(const Snapshot &s);
    void set_selected(const QString &id);
    QSize sizeHint() const override {return QSize(520,520);}
    QSize minimumSizeHint() const override {return QSize(240,240);}
signals:
    void sat_chosen(const QString &id);
protected:
    void paintEvent(QPaintEvent *) override;
    void mousePressEvent(QMouseEvent *e) override;
private:
    QVector<SatInfo> sats;
    QString selected;
    //each satellite's track across the sky (the last hour, a point a minute or so)
    QHash<QString,QVector<QPointF>> tracks;//(az, el)
    QHash<QString,double> track_t;
    QHash<QString,double> seen_t;//(when it was last tracked: its track goes a minute after)
    double t_now=0;
    QPointF where(double az,double el) const;
    QRectF disk() const;
};

//each satellite's C/N0 as a bar, strongest first
class Cn0Bars:public QWidget
{
    Q_OBJECT
public:
    explicit Cn0Bars(QWidget *parent=nullptr);
    void update_from(const Snapshot &s);
    void set_selected(const QString &id);
    QSize sizeHint() const override;
signals:
    void sat_chosen(const QString &id);
protected:
    void paintEvent(QPaintEvent *) override;
    void mousePressEvent(QMouseEvent *e) override;
private:
    QVector<SatInfo> sats;
    QString selected;
    int row_h() const;
};

//the satellite clicked on: what's known about it, and its C/N0 and
//residual over the last 10 minutes
class SatPanel:public QWidget
{
    Q_OBJECT
public:
    explicit SatPanel(QWidget *parent=nullptr);
    void show_sat(const SatInfo *s,const QVector<QPointF> &cn0,const QVector<QPointF> &res,double t_now);
    QSize sizeHint() const override {return QSize(300,330);}
protected:
    void paintEvent(QPaintEvent *) override;
private:
    QLabel *title,*body;
    QString shown;           //(the satellite shown: another's details replace a selection)
    QVector<QPointF> cn0_hist,res_hist;
    double t_now=0;
    QRect graph_rect() const;
};

class SkyTab:public QWidget
{
    Q_OBJECT
public:
    explicit SkyTab(QWidget *parent=nullptr);
    void update_from(const Snapshot &s);
    void choose(const QString &id);
    //(the plot, for the cards over it: Get started, Getting a fix)
    QWidget *plot_area() const {return plot;}
private:
    SkyPlot *plot;
    Cn0Bars *bars;
    SatPanel *panel;
    QString selected;
    Snapshot last;
    QHash<QString,QVector<QPointF>> cn0_hist,res_hist;//(t, value), the last 10 minutes
    void refresh_panel();
};

#endif
