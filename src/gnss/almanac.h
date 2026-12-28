#ifndef GNSS_ALMANAC_H
#define GNSS_ALMANAC_H

#include "ephemeris.h"
#include "types.h"

#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace gnss {

//coarse orbit of a satellite from the almanac (GPS subframes 4/5 or Galileo
//word types 7..10). Good to a few km for weeks
struct Almanac
{
    SatId sat;
    int week=0;     //continuous GPS week of toa (Galileo: GST week + 1024)
    double toa=0;   //seconds of week
    double e=0;
    double i0=0;    //radians (the full inclination, not the offset)
    double odot=0;  //rad/s
    double sqrtA=0;
    double omg0=0,w=0,m0=0;//radians
    double af0=0,af1=0;
    int health=0;
    //BeiDou's reduced almanac (B-CNAV1 page type 2): e 0, the nominal
    //inclination, no rate of the node, and phases to +-1.4 degrees, so
    //hundreds of km out. A midi one (page type 4) has all of the orbit
    bool reduced() const {return (sat.system==System::BeiDou)&&(e==0)&&(odot==0);}
};

//an almanac as an ephemeris (no harmonics) so the same orbit code works
Ephemeris ephemeris_from_almanac(const Almanac &a);

class AlmanacStore
{
public:
    //replaces any older one for the satellite (a full one isn't replaced by
    //a reduced one up to a week newer, which is less good)
    void add(const Almanac &a);
    bool get(const SatId &sat,Almanac &a) const;
    void remove(const SatId &sat){alm.erase(sat);}
    std::vector<Almanac> all() const;
    int count(System system) const;

    //YUMA text (GPS, the format navcen publishes) and the same layout for Galileo
    bool load_yuma(const std::string &filename,System system,std::string &error);
    bool save_yuma(const std::string &filename,System system) const;

private:
    std::map<SatId,Almanac> alm;
};

}

#endif
