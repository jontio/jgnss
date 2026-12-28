#ifndef GNSS_SATPOS_H
#define GNSS_SATPOS_H

#include "ephemeris.h"

namespace gnss {

struct SatPosOptions
{
    bool use_clock_correction=true;       //af0,af1,af2
    bool use_relativistic_correction=true;//eccentricity correction
    bool use_tgd_correction=true;         //GPS TGD, Galileo BGD(E1,E5b)
};

//Kepler's equation, E - e sin E = M, for the eccentric anomaly E (rad), by
//Newton-Raphson as the Octave does it. iterations, if asked for, is how
//many steps it took
double eccentric_anomaly(double M,double e,int *iterations=nullptr);

//position (ECEF, m) of a satellite from one ephemeris (or almanac made into
//one). towreq is the sv's own (uncorrected) time if correct_for_sv_time else
//GPS time. GPS uses the writeup's maths exactly; Galileo uses its own GM,
//the clock about toc and BGD(E1,E5b) for E1 only users
void satellite_position(const Ephemeris &eph,int weekreq,double towreq,bool correct_for_sv_time,const SatPosOptions &opt,double ecef[3],double &sv_clock_bias);

//calculate sat positions. port of satposcalulator_class.m
class SatPosCalculator
{
public:
    explicit SatPosCalculator(const EphemerisStore &store):store(store){}

    //corrections that go into sv_clock_bias. all true for best results
    bool use_clock_correction=true;       //af0,af1,af2
    bool use_relativistic_correction=true;//eccentricity correction
    bool use_tgd_correction=true;         //total group delay for L1 C/A

    //outputs of getpos
    double ECEF[3]={0,0,0};
    double sv_clock_bias=0;
    const Ephemeris *ephemeris=nullptr;
    std::string error;

    //towreq is sv time received for L1 receivers if correct_for_sv_time==true
    //else it's gps time. returns false (and sets error) if there is no
    //ephemeris within 4 hours
    bool getpos(const SatId &sv,int weekreq,double towreq,bool correct_for_sv_time);
    //the same from a particular ephemeris (of the store)
    bool getpos(const Ephemeris &eph,int weekreq,double towreq,bool correct_for_sv_time);

    double max_age=4*60*60;//seconds from toe an ephemeris can be used

private:
    const EphemerisStore &store;
};

}

#endif
