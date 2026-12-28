#ifndef GNSS_GUI_HEIGHTS_H
#define GNSS_GUI_HEIGHTS_H

//Heights above sea level in one system everywhere (the Points, Navigate,
//Map and RTK tabs, the tooltips, the exports): NZVD2016, New Zealand's
//vertical datum, wherever LINZ's NZGeoid2016 covers the place (its grid,
//25 to 60 S and 160 to 190 E, which the Datums page fetches into the
//products' cache); elsewhere, or until it's loaded, EGM96's, the receiver's
//geoid, and said so.
//
//  NZVD2016 height = NZGD2000 ellipsoidal height - NZGeoid2016's N there
//  EGM96 height    = ellipsoidal height - EGM96's N there
//
//A position's NZGD2000 ellipsoidal height is its own, converted from its
//datum and date as the map converts it (mapdatum.h: a few cm from WGS84's
//in 2026); one that can't be converted (no model, its datum not known) uses
//its own, which is the same within a few cm. Before 8 December "sea level"
//was EGM96 (at the receiver) for RTK, SBAS and standalone points but
//NZVD2016 for PPP ones: up to 0.6 m apart in the towns,
//metres in the Southern Alps; and a height typed in went
//through EGM96 at the receiver whatever it was. A height typed now says
//which system it's in, and is turned into an ellipsoidal height with that
//system's N at the point itself.

#include <QString>

#include <cmath>

struct SurveyPoint;
struct Position;

namespace heights {

enum System {None=0,Nzvd2016=1,Egm96=2,Ellipsoidal=3};
//(as kept in points.json: "nzvd2016", "egm96", "ellipsoidal"; "" none)
QString key(System s);
System from_key(const QString &k);
//(as shown: "NZVD2016", "EGM96", "ellipsoidal")
QString name(System s);

struct Height
{
    double value=qQNaN();
    System system=None;
    //(how it was had, for a tooltip: "NZGD2000 h 50.000 m less NZGeoid2016's
    //N 33.750 m"; or why it's EGM96's)
    QString note;
    bool ok() const {return std::isfinite(value)&&(system!=None);}
    //("16.250 m NZVD2016": the system named after the number; empty, none)
    QString text(int dp,bool unit=true) const;
};

//the geoids' heights above the ellipsoid, m (NZGeoid2016's: false with none
//loaded, or outside its grid)
bool nzgeoid_n(double lat,double lon,double &n);
double egm96_n(double lat,double lon);

//above sea level: NZVD2016 where NZGeoid2016 covers it, else EGM96's
Height sea_level(const SurveyPoint &p);
Height sea_level(const Position &p);
//(the same for a position given by its NZGD2000 (or as good) latitude,
//longitude and ellipsoidal height)
Height sea_level_at(double lat,double lon,double h);
//the NZVD2016 height alone (NaN: no geoid there), and EGM96's
double nzvd2016(const SurveyPoint &p);
double egm96(const SurveyPoint &p);

//a height typed in system S at a place (its latitude and longitude, in
//NZGD2000 or as near as a metre) as an ellipsoidal height: NaN when it
//can't be (NZVD2016 with no geoid loaded, or outside it), WHY saying so
double ellipsoidal_from(double value,System s,double lat,double lon,QString *why=nullptr);

//the system heights above sea level are shown in now, for a column's or a
//label's name: "NZVD2016" with the geoid loaded, else "EGM96"
System shown_system();
//(a sentence for the tabs' notes: which, and where the other is used)
QString about();

}

#endif
