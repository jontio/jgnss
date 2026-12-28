#include "pppplot.h"
#include "pppplotgeom.h"

#include <QFontMetricsF>
#include <QPainter>
#include <QPaintEvent>
#include <QPolygonF>

#include <cmath>

namespace {

//(a distance: whole mm under a metre (the result's own precision is a
//mm or so), else m. No cm (the user, 10 Dec 2026: "cm units should be
//avoided as its not a standard unit": "0.4 cm" is "4 mm"))
QString metres(double m)
{
    if(!std::isfinite(m))return "-";
    if(std::fabs(m)<0.9995)return QString("%1 mm").arg((std::fabs(m)<0.0005)?0.0:m*1e3,0,'f',0);
    return QString("%1 m").arg(m,0,'f',2);
}

//(the grid's unit: mm for steps under 0.1 m (10, 20 or 50 mm, labels up
//to 150), else m)
bool grid_in_metres(double step)
{
    return step>=0.1-1e-9;
}

//(the grid's step, for the scale bar: "10 mm", "0.2 m", "1 m")
QString step_text(double step)
{
    if(!grid_in_metres(step))return QString("%1 mm").arg(step*1e3,0,'f',0);
    return QString("%1 m").arg(step,0,'f',(step<1.0-1e-9)?1:0);
}

//(a grid line's coordinate in the grid's unit: mm, the plot's unit for a
//good solution; m once the grid's steps are 0.1 m or more (a reference
//up to a metre or two away), with a decimal for steps under a metre)
QString grid_label(double m,double step)
{
    if(!grid_in_metres(step))
    {
        const double v=m*1e3;
        return QString::number((std::fabs(v)<0.5)?0.0:v,'f',0);
    }
    const int dp=(step<1.0-1e-9)?1:0;
    return QString::number((std::fabs(m)<0.5*step)?0.0:m,'f',dp);
}

//(the heading: which way is which, and the grid's unit)
QString heading(double step)
{
    return grid_in_metres(step)?QString("N up  E right  (m)"):QString("N up  E right  (mm)");
}

}

PppPlot::PppPlot(QWidget *parent):QWidget(parent)
{
    setMinimumHeight(150);
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
}

void PppPlot::set_result(const pppjob::Result &res,int interval_s)
{
    r=res;
    interval=interval_s;
    have=true;
    //(what the ellipses are: the result's 1 sigma, and what that is)
    setToolTip("The ellipses are the result's 1 sigma (dashed) and 2 sigma (dotted).\n"+pppjob::sigma_tooltip(r));
    update();
}

void PppPlot::set_comparison(bool have_it,const QString &name,double east,double north,const QString &d)
{
    //(the comparison's offsets are the result from the reference; the plot
    //draws the reference from the result, at the solution in the middle.
    //Until 7 December it drew the result's offsets as the reference's place,
    //mirrored through the solution)
    have_ref=have_it&&std::isfinite(east)&&std::isfinite(north);
    ref_name=name;
    ref_e=have_ref?-east:0;
    ref_n=have_ref?-north:0;
    datum=d.isEmpty()?QString("ITRF2020"):d;
    update();
}

void PppPlot::clear()
{
    have=false;
    setToolTip(QString());
    update();
}

void PppPlot::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(),QColor(250,251,252));
    p.setPen(QPen(QColor(207,216,220),1));
    p.drawRect(rect().adjusted(0,0,-1,-1));

    const QFont small=p.font();
    QFont tiny=small;
    tiny.setPointSizeF(qMax(7.0,small.pointSizeF()-1.0));

    sol_label=ref_label=QRectF();
    if(!have)
    {
        p.setFont(small);
        p.setPen(QColor(120,130,135));
        p.drawText(rect().adjusted(12,12,-12,-12),Qt::AlignCenter,
                   "No result to show");
        return;
    }

    //(the scale: centred on the solution, showing the 2-sigma ellipse with
    //room, and the reference when it's within reach (2 m); a 10 mm grid for a
    //good solution, so the ellipse is more than a dot)
    const double se=std::isfinite(r.sigma_enu[0])?r.sigma_enu[0]:0.001;
    const double sn=std::isfinite(r.sigma_enu[1])?r.sigma_enu[1]:0.001;
    const pppplotgeom::Scale sc=have_ref?pppplotgeom::plan_scale(se,sn,ref_e,ref_n):pppplotgeom::plan_scale(se,sn);
    const double half=sc.half,step=sc.step;

    const pppplotgeom::Frame fr=pppplotgeom::frame(width(),height(),half);
    const double scale=fr.scale;
    const QPointF c(fr.cx,fr.cy);
    auto sp=[&](double e,double n){return QPointF(c.x()+e*scale,c.y()-n*scale);};
    //(the plot square, which can be narrower than the widget)
    const QRectF square(c.x()-half*scale,c.y()-half*scale,2*half*scale,2*half*scale);

    //the grid, and the axes through the solution
    p.setFont(tiny);
    const int n=(int)std::floor(half/step+1e-9);
    for(int k=-n;k<=n;k++)
    {
        const double d=k*step;
        const QPointF v0=sp(d,-half),v1=sp(d,half),h0=sp(-half,d),h1=sp(half,d);
        p.setPen(QPen((k==0)?QColor(150,160,166):QColor(226,231,234),(k==0)?1.0:0.8));
        p.drawLine(v0,v1);
        p.drawLine(h0,h1);
    }
    //(the grid's coordinates, mm (m on a grid of 0.1 m or more): east along
    //the bottom inside the plot, north at its left)
    p.setPen(QColor(120,130,135));
    for(int k=-n;k<=n;k++)
    {
        if(k==0)continue;
        const double d=k*step;
        const QPointF v=sp(d,-half),g=sp(-half,d);
        p.drawText(QRectF(v.x()-24,square.bottom()-13,48,12),Qt::AlignHCenter|Qt::AlignVCenter,grid_label(d,step));
        //(the bottom-left corner's north label would sit on the east one)
        if(k!=-n)
            p.drawText(QRectF(square.left()-30,g.y()-6,26,12),Qt::AlignRight|Qt::AlignVCenter,grid_label(d,step));
    }
    //(N up, E right, and the grid's unit)
    p.setPen(QColor(96,108,114));
    p.drawText(QRectF(6,4,120,14),Qt::AlignLeft|Qt::AlignVCenter,heading(step));

    //the 1-sigma ellipse: axis aligned (the result has no correlation)
    const double rx=qMax(se*scale,1.0),ry=qMax(sn*scale,1.0);
    p.setPen(QPen(QColor(21,101,192,220),1.6,Qt::DashLine));
    p.setBrush(QColor(21,101,192,38));
    p.drawEllipse(c,rx,ry);
    //(twice the sigma faintly, so the 95% region reads)
    p.setPen(QPen(QColor(21,101,192,90),1.0,Qt::DotLine));
    p.setBrush(Qt::NoBrush);
    p.drawEllipse(c,2*rx,2*ry);

    //the solution
    p.setPen(QPen(Qt::white,1.5));
    p.setBrush(QColor(21,101,192));
    p.drawEllipse(c,4.5,4.5);
    QFont bold=small;
    bold.setBold(true);
    //(its label, the datum, and the reference's, its name and distance,
    //placed so neither covers the other or the other's marker (10 Dec 2026,
    //the user's screenshot: a reference 23 mm off on a 100 mm plot had its
    //label on the datum's). Above right of each by default; else the pair
    //of places that overlap least, each label preferring the side away from
    //the other point)
    const QString ref_text=have_ref?QString("%1  %2").arg(ref_name.isEmpty()?QString("the reference"):ref_name,
                                                          metres(std::hypot(ref_e,ref_n))):QString();
    const bool ref_inside=have_ref&&!pppplotgeom::off_plot(ref_e,ref_n,half);
    const QPointF q=ref_inside?sp(ref_e,ref_n):c;
    const QFontMetricsF bfm(bold),sfm(small);
    const QSizeF sol_size(bfm.horizontalAdvance(datum)+4,bfm.height());
    const QSizeF ref_size(sfm.horizontalAdvance(ref_text)+4,sfm.height());
    auto sol_at=[&](int k)
    {
        QRectF r(QPointF(0,0),sol_size);
        if(k==0)r.moveBottomLeft(c+QPointF(7,-3));
        else if(k==1)r.moveTopLeft(c+QPointF(7,3));
        else if(k==2)r.moveBottomRight(c+QPointF(-7,-3));
        else r.moveTopRight(c+QPointF(-7,3));
        return r;
    };
    auto ref_at=[&](int k)
    {
        QRectF r(QPointF(0,0),ref_size);
        if(k==0)r.moveCenter(QPointF(q.x()+10+ref_size.width()/2,q.y()));
        else if(k==1)r.moveCenter(QPointF(q.x()-10-ref_size.width()/2,q.y()));
        else if(k==2)r.moveCenter(QPointF(q.x(),q.y()-10-ref_size.height()/2));
        else r.moveCenter(QPointF(q.x(),q.y()+10+ref_size.height()/2));
        return r;
    };
    const QRectF sol_disc(c-QPointF(6,6),QSizeF(12,12)),ref_disc(q-QPointF(9,9),QSizeF(18,18));
    //(the words already there: the heading at the top left, the scale bar
    //and the key at the bottom)
    const QRectF head_r(4,2,QFontMetricsF(tiny).horizontalAdvance(heading(step))+8,16);
    const QRectF foot_r(0,height()-26,width(),26);
    const QRectF inside=QRectF(rect()).adjusted(1,1,-1,-1);
    auto area=[](const QRectF &a,const QRectF &b)
    {
        const QRectF i=a.intersected(b);
        return i.isValid()?i.width()*i.height():0.0;
    };
    auto out=[&](const QRectF &r){return r.width()*r.height()-area(r,inside);};
    auto cost=[&](const QRectF &s,const QRectF &r)
    {
        double x=1000*(area(s,r)+area(s,ref_disc)+area(r,sol_disc))+50*(out(s)+out(r))+5*(area(s,head_r)+area(s,foot_r));
        if(ref_inside)x+=5*(area(r,head_r)+area(r,foot_r));
        return x;
    };
    int sol_k=0,ref_k=0;
    if(ref_inside&&(cost(sol_at(0),ref_at(0))>0))
    {
        //(the direction from the solution to the reference, on the screen)
        QPointF u=q-c;
        const double len=std::hypot(u.x(),u.y());
        u=(len>0)?u/len:QPointF(1,0);
        const QPointF sol_dir[4]={{1,-1},{1,1},{-1,-1},{-1,1}},ref_dir[4]={{1,0},{-1,0},{0,-1},{0,1}};
        double best=1e300;
        for(int a=0;a<4;a++)
            for(int b=0;b<4;b++)
            {
                const double pref=(sol_dir[a].x()*u.x()+sol_dir[a].y()*u.y())/std::sqrt(2.0)-
                                  (ref_dir[b].x()*u.x()+ref_dir[b].y()*u.y());
                const double x=cost(sol_at(a),ref_at(b))+pref;
                if(x<best)
                {
                    best=x;
                    sol_k=a;
                    ref_k=b;
                }
            }
    }
    sol_label=sol_at(sol_k);
    ref_label=ref_inside?ref_at(ref_k):QRectF();
    p.setFont(bold);
    p.setPen(QColor(21,101,192));
    p.drawText(sol_label,Qt::AlignLeft|Qt::AlignVCenter,datum);

    //(the reference: a cross and the vector from the solution when it is in
    //the plot, else an arrow at the plot's edge in its direction, with how
    //far away it is and which way)
    if(have_ref)
    {
        const QString name=ref_name.isEmpty()?QString("the reference"):ref_name;
        const double dist=std::hypot(ref_e,ref_n);
        if(ref_inside)
        {
            p.setPen(QPen(QColor(211,47,47),1.6,Qt::DashLine));
            p.setBrush(Qt::NoBrush);
            p.drawLine(c,q);
            p.setPen(QPen(Qt::white,2.5));
            p.setBrush(QColor(211,47,47));
            p.drawEllipse(q,5.5,5.5);
            p.setPen(QPen(Qt::white,1));
            p.drawLine(q+QPointF(-8,0),q+QPointF(8,0));
            p.drawLine(q+QPointF(0,-8),q+QPointF(0,8));
            //(its name and how far it is, where it was placed above)
            const QString &label=ref_text;
            p.setFont(small);
            const QRectF tr=ref_label;
            p.setPen(QColor(255,255,255,220));
            for(int dx=-1;dx<=1;dx++)for(int dy=-1;dy<=1;dy++)if(dx||dy)p.drawText(tr.translated(dx,dy),Qt::AlignLeft|Qt::AlignVCenter,label);
            p.setPen(QColor(211,47,47));
            p.drawText(tr,Qt::AlignLeft|Qt::AlignVCenter,label);
        }
        else if(dist>0)
        {
            //(the edge point in its direction, and the arrow pointing out
            //of the plot towards it)
            const double m=std::max(std::fabs(ref_e),std::fabs(ref_n));
            const QPointF head=sp(ref_e/m*half,ref_n/m*half);
            const QPointF dir(ref_e/dist,-ref_n/dist);
            const QPointF tail=head-dir*28.0;
            p.setPen(QPen(QColor(211,47,47),2.0,Qt::SolidLine,Qt::RoundCap));
            p.setBrush(Qt::NoBrush);
            p.drawLine(tail,head);
            const QPointF norm(-dir.y(),dir.x());
            QPolygonF arrow;
            arrow<<head<<(head-dir*10.0+norm*5.0)<<(head-dir*10.0-norm*5.0);
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(211,47,47));
            p.drawPolygon(arrow);
            //(the label: the distance and the bearing. It is often wider
            //than the plot square, so it goes in the free space beside the
            //square on the arrow's side; inside only when there is none)
            const QString t=QString("%1 %2 m at %3 deg")
                .arg(name).arg(dist,0,'f',2).arg(pppplotgeom::bearing_deg(ref_e,ref_n),0,'f',0);
            p.setFont(small);
            const QFontMetricsF fm(p.font());
            QRectF tr(0,0,fm.horizontalAdvance(t)+8,fm.height()+2);
            bool beside=false;
            //(the gap on the left clears the north grid labels)
            if(head.x()<=c.x()&&(square.left()-34-tr.width()>=2))
            {
                tr.moveTopLeft(QPointF(square.left()-34-tr.width(),head.y()-tr.height()/2));
                beside=true;
            }
            else if((head.x()>c.x())&&(square.right()+8+tr.width()<=width()-2))
            {
                tr.moveTopLeft(QPointF(square.right()+8,head.y()-tr.height()/2));
                beside=true;
            }
            if(!beside)
            {
                tr.moveCenter(head-dir*(28.0+6.0+tr.width()/2.0));
                const QRectF keep=square.adjusted(2,2,-2,-2);
                if(tr.left()<keep.left())tr.moveLeft(keep.left());
                if(tr.right()>keep.right())tr.moveRight(keep.right());
            }
            if(tr.top()<1)tr.moveTop(1);
            if(tr.bottom()>height()-1)tr.moveBottom(height()-1);
            //(a plate, so the grid and its labels don't show through)
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(250,251,252,235));
            p.drawRoundedRect(tr.adjusted(-2,-1,2,1),3,3);
            p.setPen(QColor(255,255,255,220));
            for(int dx=-1;dx<=1;dx++)for(int dy=-1;dy<=1;dy++)if(dx||dy)p.drawText(tr.translated(dx,dy),Qt::AlignLeft|Qt::AlignVCenter,t);
            p.setPen(QColor(211,47,47));
            p.drawText(tr,Qt::AlignLeft|Qt::AlignVCenter,t);
        }
    }

    //(the scale bar; the ellipses' key, short, at the right)
    p.setFont(tiny);
    const double bar=step*scale;
    const QPointF b0(14,height()-9),b1(b0.x()+bar,b0.y());
    p.setPen(QPen(QColor(96,108,114),2));
    p.drawLine(b0,b1);
    p.drawLine(b0+QPointF(0,-3),b0+QPointF(0,3));
    p.drawLine(b1+QPointF(0,-3),b1+QPointF(0,3));
    p.drawText(QRectF(b1.x()+4,b1.y()-6,80,12),Qt::AlignLeft|Qt::AlignVCenter,step_text(step));
    p.setPen(QColor(120,130,135));
    p.drawText(QRectF(14,height()-23,width()-28,12),Qt::AlignRight|Qt::AlignVCenter,
               "1 sigma dashed, 2 sigma dotted");
}
