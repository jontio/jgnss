#ifndef GNSS_GUI_PPPPLOT_H
#define GNSS_GUI_PPPPLOT_H

//The PPP tab's plan view: the solution at the centre with its 1-sigma (and
//2-sigma) error ellipse, north up and east right, and the reference survey
//point when one is configured, placed by the tab's comparison (in the
//reference's own datum: pppjob::compare). The scale shows the 2-sigma
//ellipse with room, on a grid of at least a cm, and a reference within 2 m
//too (the ellipse smaller then), with its name and distance; one further
//off is an arrow at the plot's edge pointing to it, labelled with the
//distance and bearing. The result carries east, north and up
//sigmas but no correlation, so the ellipse's axes are the east and north
//1-sigmas (axis aligned). The scale and direction are pppplotgeom's pure
//functions (tested without a display).

#include "pppjob.h"

#include <QRectF>
#include <QWidget>

class PppPlot:public QWidget
{
public:
    explicit PppPlot(QWidget *parent=nullptr);
    void set_result(const pppjob::Result &r,int interval_s);
    //(the comparison: the result EAST and NORTH of the reference (m), in
    //DATUM, which also names the solution; without one, DATUM alone)
    void set_comparison(bool have,const QString &name,double east,double north,const QString &datum);
    void clear();
    QSize sizeHint() const override {return QSize(380,220);}
    QSize minimumSizeHint() const override {return QSize(240,150);}
    //(tests: where the last painting put the solution's label and the
    //reference's (empty when it's off the plot or there's none))
    QRectF solution_label_rect() const {return sol_label;}
    QRectF reference_label_rect() const {return ref_label;}
protected:
    void paintEvent(QPaintEvent *) override;
private:
    bool have=false;
    pppjob::Result r;
    int interval=-1;
    bool have_ref=false;
    QString ref_name;
    QString datum="ITRF2020";        //(the solution's label: the comparison's datum)
    double ref_e=0,ref_n=0;          //(the reference from the solution, m)
    QRectF sol_label,ref_label;
};

#endif
