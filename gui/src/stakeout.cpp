#include "stakeout.h"
#include "mapdatum.h"

#include <algorithm>
#include <cmath>

namespace stakeout {

double target_accuracy(const SurveyPoint &t,QString *what)
{
    const double two=std::isfinite(t.sigma_h)?2*t.sigma_h:0.0;
    double a=0;
    QString w;
    switch(t.mode)
    {
    case 8:
        a=0;
        w="the point's exact (a design point)";
        break;
    case 9:
        //(a LINZ mark's copy: its coordinates LINZ's, good to mm at the
        //better orders; a cadastral one's (order 6 and lower) a few cm)
        a=(t.linz.value("order").toString().toInt()>=6)?0.05:0.0;
        w="LINZ's coordinates (a geodetic mark)";
        break;
    case 10:
        //(the RTK base's antenna as it sends it: RTK's positions are
        //measured from it, so it's exact to them)
        a=0;
        w="the base's coordinates (as it sends them)";
        break;
    case 7:
        a=std::max(0.005,two);
        w="the PPP result's accuracy";
        break;
    case 4:
        a=two;
        w="the point's accuracy";
        break;
    case 5:
        a=std::max(0.10,two);
        w="the point's accuracy (RTK float)";
        break;
    case 2:
        a=std::max(0.5,two);
        w="the point's accuracy (RTK code only)";
        break;
    case 6:
        a=1.0;
        w="the point's as good as the map";
        break;
    default:
        a=std::max(1.0,two);
        w="the point's accuracy";
        break;
    }
    if(what)*what=w;
    return a;
}

Radius arrive_radius(const Position &now,const SurveyPoint &t,double speed,double tol,double set)
{
    Radius r;
    if(set>0)
    {
        r.r=set;
        r.why="as set";
        return r;
    }
    QString tw;
    const double tp=target_accuracy(t,&tw);
    //(RTK fixed: the tolerance; else the position's own accuracy, twice its sigma)
    const bool fixed=now.ok&&(now.mode==4);
    const double tn=fixed?tol:(std::isfinite(now.sigma_h)?2*now.sigma_h:5.0);
    //(moving only: a still antenna's velocity is a few cm/s of noise, which
    //would widen a stake out to 8 cm)
    const double tv=(speed>=0.3)?2*speed:0.0;
    r.r=std::max({tp,tn,tv});
    if(r.r==tv&&(tv>0))r.why="your speed";
    else if(r.r==tn)
    {
        r.why=fixed?QString("the stake-out tolerance"):QString("your position's accuracy");
        r.tolerance=fixed;
    }
    else r.why=tw;
    return r;
}

CutFill cut_fill(const Position &now,const SurveyPoint &t,double pole)
{
    CutFill c;
    if(!now.ok)
    {
        c.why="no position";
        return c;
    }
    const MapDatum *md=MapDatum::shared();
    const MapDatum::Placed a=md->place(now),p=md->place(t);
    if(!std::isfinite(p.h))
    {
        c.why=(std::isfinite(t.h_msl)&&(t.height_system=="nzvd2016"))?QString("its height is NZVD2016's, and NZGeoid2016 isn't loaded (Settings, Datums)")
                                                                      :QString("the point has no height");
        return c;
    }
    if(!std::isfinite(a.h))
    {
        c.why="no height now";
        return c;
    }
    if(!MapDatum::apart_why(a,p).isEmpty())
    {
        c.why="not both in one datum: "+MapDatum::apart_why(a,p);
        return c;
    }
    c.ok=true;
    c.fill=p.h-(a.h-(std::isfinite(pole)?pole:0.0));
    c.system=md->have_geoid()?QString("NZVD2016"):QString("ellipsoidal");
    return c;
}

QString cut_fill_text(double fill)
{
    if(!std::isfinite(fill))return QString();
    if(std::fabs(fill)<0.0005)return "ON GRADE";
    return QString("%1 %2 m").arg((fill>0)?"FILL":"CUT").arg(std::fabs(fill),0,'f',3);
}

}
