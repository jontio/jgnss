#include "heights.h"
#include "mapdatum.h"
#include "points.h"

#include "../../src/gnss/geoid.h"

namespace heights {

QString key(System s)
{
    switch(s)
    {
    case Nzvd2016:return "nzvd2016";
    case Egm96:return "egm96";
    case Ellipsoidal:return "ellipsoidal";
    case None:break;
    }
    return QString();
}

System from_key(const QString &k)
{
    const QString t=k.trimmed().toLower();
    if(t=="nzvd2016")return Nzvd2016;
    if(t=="egm96")return Egm96;
    if(t=="ellipsoidal")return Ellipsoidal;
    return None;
}

QString name(System s)
{
    switch(s)
    {
    case Nzvd2016:return "NZVD2016";
    case Egm96:return "EGM96";
    case Ellipsoidal:return "ellipsoidal";
    case None:break;
    }
    return QString();
}

QString Height::text(int dp,bool unit) const
{
    if(!ok())return QString();
    return QString("%1%2 %3").arg(value,0,'f',dp).arg(unit?" m":"",name(system));
}

bool nzgeoid_n(double lat,double lon,double &n)
{
    return MapDatum::shared()->geoid_n(lat,lon,n);
}

double egm96_n(double lat,double lon)
{
    if(!std::isfinite(lat)||!std::isfinite(lon))return qQNaN();
    return gnss::geoid_height_egm96(lat,lon);
}

//(the NZGD2000 place and ellipsoidal height of a placed position, else its
//own: NZGeoid2016's N barely changes over the metre between them, and the
//heights differ by a few cm)
static Height from_placed(const MapDatum::Placed &pl,double lat,double lon,double h,double egm_h_msl)
{
    Height r;
    double la=lat,lo=lon,hh=h;
    const bool in=pl.in_datum&&std::isfinite(pl.lat)&&std::isfinite(pl.lon);
    if(in)
    {
        la=pl.lat;
        lo=pl.lon;
        if(std::isfinite(pl.h))hh=pl.h;
    }
    double n=0;
    const MapDatum *md=MapDatum::shared();
    if(std::isfinite(hh)&&md->geoid_n(la,lo,n))
    {
        r.value=hh-n;
        r.system=Nzvd2016;
        r.note=QString("NZVD2016: its NZGD2000 ellipsoidal height %1 m less NZGeoid2016's %2 m there").arg(hh,0,'f',3).arg(n,0,'f',3)+
               (in?QString():QString(" (its own height: it couldn't be put in NZGD2000, a few tens of mm out)"));
        return r;
    }
    //(EGM96's: the receiver's own for a fix, else at the place)
    if(std::isfinite(egm_h_msl))r.value=egm_h_msl;
    else if(std::isfinite(h))r.value=h-egm96_n(lat,lon);
    if(!std::isfinite(r.value))return Height();
    r.system=Egm96;
    r.note=md->have_geoid()?QString("EGM96: outside NZGeoid2016's grid"):QString("EGM96 (approximate): %1").arg(md->geoid_note());
    return r;
}

Height sea_level(const SurveyPoint &p)
{
    //(a copy of a LINZ mark: LINZ's published NZVD2016 height as it is (its
    //levelling's, a few cm from NZGeoid2016's model of it), said so)
    if(p.linz_mark()&&std::isfinite(p.h_msl)&&(from_key(p.height_system)==Nzvd2016))
    {
        Height r;
        r.value=p.h_msl;
        r.system=Nzvd2016;
        const QString order=p.linz.value("nzvd2016_order").toString();
        r.note=QString("LINZ's published NZVD2016 height of %1%2").arg(p.linz_code(),order.isEmpty()?QString():" (order "+order+")");
        return r;
    }
    if(std::isfinite(p.h))
    {
        const MapDatum::Placed pl=MapDatum::shared()->place(p,MapDatum::ShowNzgd2000);
        return from_placed(pl,p.lat,p.lon,p.h,qQNaN());
    }
    //(no ellipsoidal height: one typed in a system whose geoid isn't
    //loaded, the ground's from the terrain: as kept, in its own system)
    Height r;
    if(!std::isfinite(p.h_msl))return r;
    r.value=p.h_msl;
    r.system=from_key(p.height_system);
    if((r.system==None)||(r.system==Ellipsoidal))r.system=Egm96;
    r.note=QString("%1, as kept: its ellipsoidal height isn't known yet").arg(name(r.system));
    return r;
}

Height sea_level(const Position &p)
{
    if(!p.ok)return Height();
    if(!std::isfinite(p.h))
    {
        Height r;
        if(!std::isfinite(p.h_msl))return r;
        r.value=p.h_msl;
        r.system=Egm96;
        r.note="EGM96, the receiver's: no ellipsoidal height";
        return r;
    }
    const MapDatum::Placed pl=MapDatum::shared()->place(p,MapDatum::ShowNzgd2000);
    return from_placed(pl,p.lat,p.lon,p.h,p.h_msl);
}

Height sea_level_at(double lat,double lon,double h)
{
    MapDatum::Placed pl;
    pl.in_datum=true;
    pl.lat=lat;
    pl.lon=lon;
    pl.h=h;
    return from_placed(pl,lat,lon,h,qQNaN());
}

double nzvd2016(const SurveyPoint &p)
{
    const Height h=sea_level(p);
    return (h.system==Nzvd2016)?h.value:qQNaN();
}

double egm96(const SurveyPoint &p)
{
    if(std::isfinite(p.h))return p.h-egm96_n(p.lat,p.lon);
    return (from_key(p.height_system)==Egm96)||p.height_system.isEmpty()?p.h_msl:qQNaN();
}

double ellipsoidal_from(double value,System s,double lat,double lon,QString *why)
{
    if(!std::isfinite(value))return qQNaN();
    switch(s)
    {
    case Ellipsoidal:return value;
    case Egm96:return value+egm96_n(lat,lon);
    case Nzvd2016:
    {
        double n=0;
        if(nzgeoid_n(lat,lon,n))return value+n;
        if(why)*why=MapDatum::shared()->have_geoid()?QString("the place is outside NZGeoid2016's grid")
                                                     :MapDatum::shared()->geoid_note();
        return qQNaN();
    }
    case None:break;
    }
    if(why)*why="no height system";
    return qQNaN();
}

System shown_system()
{
    return MapDatum::shared()->have_geoid()?Nzvd2016:Egm96;
}

QString about()
{
    const MapDatum *md=MapDatum::shared();
    if(md->have_geoid())
        return QString("Heights above sea level are NZVD2016 (LINZ's NZGeoid2016, %1) wherever its grid covers; elsewhere EGM96's, and labelled so.")
               .arg(md->geoid_name());
    return QString("Heights above sea level are EGM96's (approximate: 0.03 to 0.7 m from NZVD2016 in New Zealand's towns, metres in the Alps): %1.")
           .arg(md->geoid_note());
}

}
