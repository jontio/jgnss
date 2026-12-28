#include "routespanel.h"
#include "look.h"

#include <QGridLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

static QString length_text(double m)
{
    return (m>=1000)?QString("%1 km").arg(m/1000,0,'f',2):QString("%1 m").arg(m,0,'f',(m<100)?1:0);
}

RoutesPanel::RoutesPanel(SurveyPoints *p,QWidget *parent):QWidget(parent),points(p)
{
    QHBoxLayout *l=new QHBoxLayout(this);
    auto button=[&](const QString &icon,const QString &text,const QString &tip)
    {
        QPushButton *b=new QPushButton(icon.isEmpty()?QIcon():look::icon(icon),text,this);
        b->setToolTip(tip);
        return b;
    };
    //the routes, and what to do with one
    QVBoxLayout *c1=new QVBoxLayout();
    c1->addWidget(new QLabel("<b>Routes</b>",this));
    list=new QListWidget(this);
    list->setToolTip("double click one to rename it");
    c1->addWidget(list,1);
    QGridLayout *g1=new QGridLayout();
    new_b=button("list-add","New","a new route: then add its points from the list on the right");
    map_b=button("draw-path","New on the map","make a route on the map: click its points in order (a click elsewhere drops a new point there), double click to finish");
    go_b=button("go-next","Go","follow it on the Navigate tab (from the start again once it's done)");
    show_b=button("go-jump","Show on the map","draw it on the map");
    rev_b=button("view-refresh","Reverse","the other way round: the last point first");
    ren_b=button("","Rename...","its name");
    del_b=button("edit-delete","Delete","forget the route (its points stay)");
    g1->addWidget(new_b,0,0);
    g1->addWidget(map_b,0,1);
    g1->addWidget(go_b,1,0);
    g1->addWidget(show_b,1,1);
    g1->addWidget(rev_b,2,0);
    g1->addWidget(ren_b,2,1);
    g1->addWidget(del_b,3,0);
    c1->addLayout(g1);
    l->addLayout(c1,1);
    l->addSpacing(10);
    //the one chosen's points, in order
    QVBoxLayout *c2=new QVBoxLayout();
    c2->addWidget(new QLabel("<b>Its points, in order</b> (drag them into another)",this));
    order=new QListWidget(this);
    order->setDragDropMode(QAbstractItemView::InternalMove);
    order->setDefaultDropAction(Qt::MoveAction);
    order->setSelectionMode(QAbstractItemView::SingleSelection);
    c2->addWidget(order,1);
    QHBoxLayout *b2=new QHBoxLayout();
    up_b=button("arrow-up","Up","sooner on the route");
    down_b=button("arrow-down","Down","later on the route");
    out_b=button("edit-delete","Take out","take this point out of the route (it stays a point)");
    b2->addWidget(up_b);
    b2->addWidget(down_b);
    b2->addWidget(out_b);
    c2->addLayout(b2);
    l->addLayout(c2,1);
    l->addSpacing(10);
    //all the points, to add
    QVBoxLayout *c3=new QVBoxLayout();
    c3->addWidget(new QLabel("<b>The survey points</b> (double click one to add it)",this));
    all=new QListWidget(this);
    all->setSelectionMode(QAbstractItemView::ExtendedSelection);
    //(every other row shaded (the user, 10 Dec 2026, of the PPP Days list:
    //"rows have a slight different shade to make it more clear what row is
    //what"): the routes, a route's points and the survey points)
    for(QListWidget *w:{list,order,all})look::alternate_rows(w);
    c3->addWidget(all,1);
    add_b=button("go-previous","Add to the route","the points chosen here on the end of the route, in the list's order");
    c3->addWidget(add_b);
    l->addLayout(c3,1);

    connect(list,&QListWidget::currentRowChanged,this,[this](int){if(!filling)refill_order();});
    connect(list,&QListWidget::itemDoubleClicked,this,[this]{ren_b->click();});
    connect(new_b,&QPushButton::clicked,this,[this]
    {
        const QString id=points->add_route(points->next_route_name(),{});
        for(int i=0;i<list->count();i++)if(list->item(i)->data(Qt::UserRole).toString()==id)list->setCurrentRow(i);
    });
    connect(map_b,&QPushButton::clicked,this,&RoutesPanel::make_on_map);
    connect(go_b,&QPushButton::clicked,this,[this]{if(!current().isEmpty())emit follow(current());});
    connect(show_b,&QPushButton::clicked,this,[this]{if(!current().isEmpty())emit show_on_map(current());});
    connect(rev_b,&QPushButton::clicked,this,[this]{if(!current().isEmpty())points->reverse_route(current());});
    connect(ren_b,&QPushButton::clicked,this,[this]
    {
        const int i=points->route_index(current());
        if(i<0)return;
        bool ok=false;
        const QString n=QInputDialog::getText(this,"Rename the route","Its name:",QLineEdit::Normal,points->routes().at(i).name,&ok);
        if(ok)points->rename_route(current(),n);
    });
    connect(del_b,&QPushButton::clicked,this,[this]
    {
        const int i=points->route_index(current());
        if(i<0)return;
        const QString id=current(),name=points->routes().at(i).name;
        int kept=0;
        const QList<int> made=points->made_for(id,&kept);
        //(points dropped on the map for it: those too, or not; those there
        //before it was made always stay, as do those another route has)
        if(made.isEmpty())
        {
            QString t=QString("Delete %1? Its points stay.").arg(name);
            if(kept)t+=QString("\n\n(%1 point%2 dropped for it another route has too.)").arg(kept).arg((kept==1)?"":"s");
            if(QMessageBox::question(this,"Delete a route",t)==QMessageBox::Yes)points->delete_route(id);
            return;
        }
        QStringList names;
        for(int r:made)names<<points->list().at(r).name;
        QMessageBox box(QMessageBox::Question,"Delete a route",QString("Delete %1?").arg(name),QMessageBox::NoButton,this);
        QString info=QString("%1 point%2 dropped on the map for it: %3.").arg(made.size()).arg((made.size()==1)?" was":"s were").arg(names.join(", "));
        if(kept)info+=QString(" (%1 more another route has too, which stay%2.)").arg(kept).arg((kept==1)?"s":"");
        info+=" The points that were there before it stay either way.";
        box.setInformativeText(info);
        QPushButton *both=box.addButton(QString("Delete the route and %1").arg((made.size()==1)?QString("that point"):QString("those %1 points").arg(made.size())),QMessageBox::DestructiveRole);
        QPushButton *only=box.addButton("Delete the route only",QMessageBox::AcceptRole);
        box.addButton(QMessageBox::Cancel);
        box.setDefaultButton(only);
        box.exec();
        if(box.clickedButton()==both)points->delete_route(id,true);
        else if(box.clickedButton()==only)points->delete_route(id,false);
    });
    connect(up_b,&QPushButton::clicked,this,[this]{move(-1);});
    connect(down_b,&QPushButton::clicked,this,[this]{move(1);});
    connect(out_b,&QPushButton::clicked,this,[this]
    {
        const int i=points->route_index(current());
        const int k=order->currentRow();
        if((i<0)||(k<0)||(k>=points->routes().at(i).points.size()))return;
        QStringList ids=points->routes().at(i).points;
        ids.removeAt(k);
        points->set_route_points(current(),ids);
        if(!ids.isEmpty())order->setCurrentRow(qMin(k,(int)ids.size()-1));
    });
    connect(add_b,&QPushButton::clicked,this,&RoutesPanel::add_chosen);
    connect(all,&QListWidget::itemDoubleClicked,this,[this](QListWidgetItem *it)
    {
        const int i=points->route_index(current());
        if(i<0)return;
        QStringList ids=points->routes().at(i).points;
        ids.push_back(it->data(Qt::UserRole).toString());
        points->set_route_points(current(),ids);
    });
    //(dragged into another order: a move, or as some Qt's do it, a copy then
    //the old one removed; read once it's settled)
    connect(order->model(),&QAbstractItemModel::rowsMoved,this,[this]{if(!filling)QTimer::singleShot(0,this,&RoutesPanel::order_changed);});
    connect(order->model(),&QAbstractItemModel::rowsRemoved,this,[this]{if(!filling)QTimer::singleShot(0,this,&RoutesPanel::order_changed);});
    connect(points,&SurveyPoints::routes_changed,this,&RoutesPanel::refill);
    connect(points,&SurveyPoints::changed,this,&RoutesPanel::refill);
    refill();
}

QString RoutesPanel::current() const
{
    const QListWidgetItem *it=list->currentItem();
    return it?it->data(Qt::UserRole).toString():QString();
}

void RoutesPanel::refill()
{
    const QString was=current();
    filling=true;
    list->clear();
    for(const SurveyRoute &r:points->routes())
    {
        QString t=QString("%1 — %2 point%3, %4").arg(r.name).arg(r.points.size()).arg((r.points.size()==1)?"":"s").arg(length_text(points->route_length(r.id)));
        if(!r.points.isEmpty()&&(r.at>=r.points.size()))t+=" (done)";
        else if(r.at>0)t+=QString(" (%1 of %2 next)").arg(r.at+1).arg(r.points.size());
        QListWidgetItem *it=new QListWidgetItem(look::icon("draw-path"),t,list);
        it->setData(Qt::UserRole,r.id);
    }
    int sel=list->count()-1;
    for(int i=0;i<list->count();i++)if(list->item(i)->data(Qt::UserRole).toString()==was)sel=i;
    if(list->count())list->setCurrentRow(sel);
    filling=false;
    const bool any=list->count()>0;
    for(QPushButton *b:{go_b,show_b,rev_b,ren_b,del_b,up_b,down_b,out_b,add_b})b->setEnabled(any);
    refill_order();
    refill_all();
}

void RoutesPanel::refill_order()
{
    filling=true;
    //(the row chosen kept for the same route only: another's row of that
    //number is another point, which Up, Down or Take out would then move)
    const int keep=(current()==order_of)?order->currentRow():-1;
    order_of=current();
    order->clear();
    const int i=points->route_index(current());
    if(i>=0)
    {
        const SurveyRoute &r=points->routes().at(i);
        for(int k=0;k<r.points.size();k++)
        {
            const int row=points->row_of(r.points[k]);
            const QString what=(row>=0)?QString("%1  (%2)").arg(points->list().at(row).name,Position::kind(points->list().at(row).mode)):QString("(gone)");
            QListWidgetItem *it=new QListWidgetItem(QString("%1.  %2%3").arg(k+1).arg(what).arg((k==r.at)?QString("   ← next"):QString()),order);
            it->setData(Qt::UserRole,r.points[k]);
            if(k<r.at)it->setForeground(QColor(140,140,140));
        }
        if(r.points.isEmpty())
        {
            QListWidgetItem *it=new QListWidgetItem("(none yet: add them from the survey points)",order);
            it->setFlags(Qt::NoItemFlags);
        }
        //(the one chosen stays chosen; never the "none yet" line: Take out on
        //it took a point out of an empty list, a crash)
        else if((keep>=0)&&(keep<order->count()))order->setCurrentRow(keep);
    }
    filling=false;
}

void RoutesPanel::refill_all()
{
    //(the points, the ones chosen kept chosen)
    QStringList was;
    for(const QListWidgetItem *it:all->selectedItems())was.push_back(it->data(Qt::UserRole).toString());
    all->clear();
    for(const SurveyPoint &sp:points->list())
    {
        QListWidgetItem *it=new QListWidgetItem(QString("%1  (%2)").arg(sp.name,Position::kind(sp.mode)),all);
        it->setData(Qt::UserRole,sp.id);
        it->setForeground(look::mode_colour(sp.mode).darker(115));
        if(was.contains(sp.id))it->setSelected(true);
    }
}

void RoutesPanel::order_changed()
{
    //(its points' ids as they are in the list now)
    if(filling)return;
    QStringList ids;
    for(int k=0;k<order->count();k++)
    {
        const QString id=order->item(k)->data(Qt::UserRole).toString();
        if(!id.isEmpty())ids.push_back(id);
    }
    points->set_route_points(current(),ids);
}

void RoutesPanel::move(int by)
{
    const int i=points->route_index(current());
    const int k=order->currentRow();
    if((i<0)||(k<0)||(k>=points->routes().at(i).points.size()))return;
    QStringList ids=points->routes().at(i).points;
    const int to=k+by;
    if((to<0)||(to>=ids.size()))return;
    ids.move(k,to);
    points->set_route_points(current(),ids);
    order->setCurrentRow(to);
}

void RoutesPanel::add_chosen()
{
    const int i=points->route_index(current());
    if(i<0)return;
    QStringList ids=points->routes().at(i).points;
    for(int k=0;k<all->count();k++)if(all->item(k)->isSelected())ids.push_back(all->item(k)->data(Qt::UserRole).toString());
    points->set_route_points(current(),ids);
}
