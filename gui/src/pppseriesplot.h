#ifndef GNSS_GUI_PPPSERIESPLOT_H
#define GNSS_GUI_PPPSERIESPLOT_H

//The PPP time series' plot: east, north and up from the combined position
//against the date, a panel each over one date axis, in mm. A day is a point
//with its 1-sigma bar: filled for a day used, hollow for a provisional one
//used, a red cross for one dropped as far off, grey for one left out; the
//band is the days' day-to-day scatter (WRMS) about the combined position,
//the dashed zero line. The scale is the used days' (their values, sigmas
//and scatter), so one bad day doesn't squash the rest: a day beyond it is
//drawn at the edge, an arrow with its value. A click on a day says which
//(day_clicked); hovering one says its values.

#include <QDate>
#include <QVector>
#include <QWidget>

class PppSeriesPlot:public QWidget
{
    Q_OBJECT
public:
    struct Point
    {
        QDate day;
        double d[3]={qQNaN(),qQNaN(),qQNaN()};  //(east, north, up from the combined position, m)
        double s[3]={qQNaN(),qQNaN(),qQNaN()};  //(its own sigmas, m)
        enum Kind {Used,UsedProvisional,Dropped,LeftOut};
        Kind kind=Used;
        QString note;                            //(its status, for the hover)
    };
    explicit PppSeriesPlot(QWidget *parent=nullptr);
    //(the days; the days' scatter and the combined position's sigma, m (NaN:
    //none); and the datum they're compared in, "NZGD2000")
    void set_data(const QVector<Point> &points,const double scatter[3],const double sigma[3],const QString &frame);
    void clear(const QString &why);
    void set_selected(const QDate &d);
    QSize sizeHint() const override {return QSize(640,360);}
    QSize minimumSizeHint() const override {return QSize(320,240);}
    //(tests and the hover: the day drawn nearest a widget position, within
    //a few pixels; invalid for none)
    QDate day_at(const QPointF &p) const;
    //(panel C's scale: its half height, m)
    double half_range(int c) const {return half[c];}
signals:
    void day_clicked(const QDate &d);
protected:
    void paintEvent(QPaintEvent *) override;
    void mousePressEvent(QMouseEvent *e) override;
    void mouseMoveEvent(QMouseEvent *e) override;
private:
    QVector<Point> pts;
    double scat[3]={qQNaN(),qQNaN(),qQNaN()};
    double sig[3]={qQNaN(),qQNaN(),qQNaN()};
    double half[3]={0.002,0.002,0.005};
    QString frame,empty_note;
    QDate selected,first,last;
    //(the three panels' rectangles, east at the top)
    QRectF panel(int c) const;
    //(a day's x: the middle of its day)
    double x_of(const QDate &d) const;
    void rescale();
};

#endif
