#ifndef GNSS_GUI_NAVTAB_H
#define GNSS_GUI_NAVTAB_H

//The Navigate tab, to read at a glance on the move (in a car, say): what
//kind of solution it is (standalone, SBAS, RTK float or fixed, static or
//kinematic) and how good, the speed, the direction of travel and the climb,
//where the antenna is, and a compass dial (the direction of travel up while
//moving, else north). Go to: one of the survey points (measured, or dropped
//on the map), or the route through several (made on the map), one after
//another: how far, which way, turn left or right, the height to it and how
//long at this speed; the map draws a line to it.
//
//Arriving: within a distance that's the biggest of the waypoint's own
//accuracy (an RTK fixed point's cm, a dropped one's metre), twice the
//position's now, and 2 s at the speed now: in a car tens of metres, standing
//with RTK fixed a few cm (or a distance typed). Slow, it has to be held for
//3 s (or Next); driving (from 2 m/s) a waypoint passed counts too: the
//distance growing for 3 s after coming within three times that (30 m at
//least). Close and slow (under 1 m/s, within 10 m or three times it), the
//dial becomes a close up of the point, north up, to stake it out ("go 0.12 m
//north, 0.03 m west"). The route goes on to the next by itself; each arrival
//goes in the log.

#include "points.h"
#include "snapshot.h"

#include <QHash>
#include <QWidget>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QToolButton;

class CompassView:public QWidget
{
    Q_OBJECT
public:
    explicit CompassView(QWidget *parent=nullptr);
    //moving: heading (degrees from north) up; else north up. bearing: to the
    //waypoint (NaN: none)
    void set(bool moving,double heading,double bearing,const QString &target);
    //close up to the waypoint (north up): it de east and dn north of you, m,
    //and the distance that's arriving
    void set_closeup(bool on,double de=0,double dn=0,double radius=0);
    QSize sizeHint() const override {return QSize(320,320);}
    QSize minimumSizeHint() const override {return QSize(200,200);}
protected:
    void paintEvent(QPaintEvent *) override;
private:
    bool moving=false;
    double heading=0,bearing=qQNaN();
    QString target;
    bool closeup=false;
    double c_de=0,c_dn=0,c_radius=0;
    void paint_closeup(QPainter &p,QPointF c,double r);
};

class NavTab:public QWidget
{
    Q_OBJECT
public:
    NavTab(SurveyPoints *points,QWidget *parent=nullptr);
    void update_from(const Snapshot &s);
    //go to this survey point (-1: none)
    void go_to(int row);
    //follow a route (from its next waypoint; from the start again if it's done)
    void follow_route(const QString &route_id);
    //the waypoint's row in the points (-1: none), and the route followed (empty: none)
    int target_index() const {return target_row();}
    QString followed_route() const {return following_route()?route_id():QString();}
signals:
    //the waypoint's row in the points (-1: none), for the map's line to it
    void target_changed(int row);
    //(for the log: arrivals)
    void note(const QString &text);
    //the route followed (empty: none), for the map
    void route_followed(const QString &route_id);
private:
    SurveyPoints *points;
    CompassView *compass;
    QComboBox *target;
    QToolButton *prev_b,*next_b,*again_b;
    QDoubleSpinBox *arrive_at;
    QLabel *kind,*kind_note,*speed,*speed_ms,*heading,*heading_note,*climb,*lat,*lon,*height;
    QLabel *where_datum=nullptr;//(the datum the antenna's position is shown in: the default)
    QLabel *route_info,*dist,*dist_note,*turn,*arrive,*arrive_why;
    QString target_id;       //a point's id, or route_key and a route's id: following it
    QString followed_said="\x01";//(the route followed the map was last told of)
    bool filling=false;
    Snapshot last;
    double stepped_t=qQNaN();//(the position's time arriving was last stepped at)
    //(arriving at the waypoint: for the one they're counted for)
    QString counted_id;
    double min_d=qQNaN(),last_d=qQNaN(),start_d=qQNaN();
    int growing=0,held=0;
    bool reached=false;
    QString flash;           //(what's just happened: shown a few seconds)
    qint64 flash_until=0;
    bool following_route() const;
    QString route_id() const;
    //(the route followed: its points' rows, the next one's place in them)
    QList<int> route_rows() const;
    int route_at() const;
    void refill();
    void choose(const QString &id);
    int target_row() const;
    //the distance that's arriving now, and why that much
    double arrive_radius(const Position &p,const SurveyPoint &t,QString &why) const;
    void step_arrival();
    void arrived(const SurveyPoint &t,double d,double b,const QString &how,bool passed);
    void refresh();
};

#endif
