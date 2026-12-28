#ifndef GNSS_ERP_H
#define GNSS_ERP_H

//Earth rotation parameters: the pole's x and y (arcseconds), UT1-UTC (s) and
//their rates, per MJD, from the IGS ERP files (finite differences of the
//celestial pole for the pole tide). Linearly interpolated between the file's
//days.

#include <cmath>
#include <string>
#include <vector>

namespace gnss {

class ErpReader
{
public:
    //(a record that can't be the Earth's rotation is left out and said in
    //warnings(): a number that isn't finite, a pole beyond 2 arcseconds or
    //UT1-UTC beyond 1 s (which is also how units guessed wrong from the
    //header show), a day that doesn't move on from the one before; a file
    //with none left is refused)
    bool read(const std::string &filename,std::string &err);
    //(at a GPS week and time of week: x, y (arcsec), UT1-UTC (s); between
    //the file's records linearly, and within a day beyond its first or last
    //record that record held: Wuhan's final and rapid files have one record,
    //at noon, and the IGS weekly file's last is Saturday's noon, so the pole
    //tide was left out for all of a WUM day but one epoch and for the IGS
    //Saturdays' afternoons (the pole moves about 0.5 mas a day, a few
    //micrometres of pole tide). false further out)
    bool at(int week,double tow,double &x,double &y,double &ut1) const;
    //(the day's mean, for a rotation matrix)
    bool at_mean(int week,double &x,double &y,double &ut1) const {return at(week,302400.0,x,y,ut1);}
    size_t records() const {return mjd.size();}
    //(how far beyond its first and last record a record is held, days: 1;
    //0 gives the reader before 7 December 2026, for the harness's
    //comparisons)
    double hold_days=1.0;
    const std::vector<std::string> &warnings() const {return warn;}
private:
    std::vector<double> mjd,x_,y_,u_;
    std::vector<std::string> warn;
};

}

#endif
