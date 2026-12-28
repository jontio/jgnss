#ifndef GNSS_GUI_ROUTESPANEL_H
#define GNSS_GUI_ROUTESPANEL_H

//The Routes tab: the routes (each one's name, how many points, how long and
//how far along), the one chosen's points in order (dragged, or Up and Down,
//into another order; taken out), and all the survey points, to add to it.
//A route's made here (New, then its points added) or on the map (New on the
//map: its route button). Go follows it on the Navigate tab (from the start
//again once it's done); Show on the map draws it there.

#include "points.h"

#include <QWidget>

class QListWidget;
class QPushButton;

class RoutesPanel:public QWidget
{
    Q_OBJECT
public:
    RoutesPanel(SurveyPoints *points,QWidget *parent=nullptr);
signals:
    void follow(const QString &route_id);
    void show_on_map(const QString &route_id);
    //New on the map: the map's route tool
    void make_on_map();
private:
    SurveyPoints *points;
    QListWidget *list,*order,*all;
    QPushButton *new_b,*map_b,*go_b,*show_b,*rev_b,*ren_b,*del_b,*up_b,*down_b,*out_b,*add_b;
    bool filling=false;
    QString order_of;        //(the route whose points the order list has)
    QString current() const;
    void refill();
    void refill_order();
    void refill_all();
    void order_changed();
    void move(int by);
    void add_chosen();
};

#endif
