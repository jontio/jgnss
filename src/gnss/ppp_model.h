#ifndef GNSS_PPP_MODEL_H
#define GNSS_PPP_MODEL_H

//The PPP estimator's observation model pieces that hold state or are shared
//between epochs, kept apart from ppp.cpp's batch adjustment: the station's
//displacement by the tides, and the carrier phase wind-up along each
//satellite's arcs.
//
//The estimator calls PppEpochEnv::at() once per epoch and adds env.tide to
//the station position it ranges from (that position is IGS/ITRF's tide-free
//one, and the tide includes its permanent part: tides.h's convention). Per
//satellite per epoch it asks PppWindup::at() for the cycles that come off the
//observed phase (the ambiguity absorbs the whole cycles; the model's phase,
//too, only needs the fractional part shifted), and leaves the satellite out
//where that says false or where windup.h's attitude_turn says the nominal
//attitude is in doubt. The hydrostatic delay and the mapping functions come
//from GPT3 (gpt3.h): Gpt3Model::at() once an epoch gives that epoch's zenith
//delay and Gpt3Site::mapping() each observation's factors.

#include "types.h"

#include <map>
#include <utility>

namespace gnss {

class ErpReader;
struct BlqEntry;

//one epoch's station environment, the same for every satellite
struct PppEpochEnv
{
    double mjd=0;              //(the GPS time as a Modified Julian Date)
    double sun[3]={0,0,0};     //(m, ECEF: sun_moon_ecef's, about 1e-4 of the
    double moon[3]={0,0,0};    // distance in direction and range)
    double tide[3]={0,0,0};    //(m, ECEF: the solid Earth tide plus the pole
                               // tide, to add to the station's position)
    //(for a station at rx (m, ECEF) at a GPS week and time of week. erp
    //gives UT1-UTC, for the Sun and Moon, and the pole, for the pole tide;
    //null (or a time outside its span) leaves UT1-UTC 0 and the pole tide
    //out, which costs at most 0.9 s of rotation and 7 mm across. ocean,
    //the station's BLQ entry, adds the ocean tide loading to the tide when
    //given; off by default (the design keeps it a validation-only option
    //for now))
    void at(const double rx[3],int week,double tow,const ErpReader *erp,
            const BlqEntry *ocean=nullptr);
};

//The azimuth (degrees, 0 to 360) ANTEX gives a satellite antenna's
//azimuth-dependent PCV at: ANTEX 1.4 counts it "clockwise from the y-axis
//toward the x-axis when looking in the direction of the negative z-axis or
//toward deep space", in the IGS axes windup.h's nominal_attitude() gives (z
//to the Earth's centre, y along the solar panels' axis, x completing a
//right-handed set toward the Sun's side). los is the line of sight from the
//satellite to the station; x and y the body axes (unit vectors, ECEF). The
//+y direction is 0, +x 90. Galileo's igs20 patterns are azimuth-dependent
double antex_satellite_azimuth(const double los[3],const double x[3],const double y[3]);

//The carrier phase wind-up (cycles) along each satellite's arcs, with the
//satellites' nominal yaw-steering attitude (windup.h; no ORBEX attitude yet,
//so the callers drop the satellites through the noon and midnight turns and
//the shadow with attitude_turn). Call at() once per satellite per epoch, in
//time order, with the epoch's Sun from PppEpochEnv.
class PppWindup
{
public:
    //(the cycles to take off the observed phase: at an arc's first epoch the
    //count starts at 0 and the branch nearest the previous epoch's is kept
    //after it. rs the satellite's position (m, ECEF, from the SP3), rr the
    //station's (m, ECEF, tides in or not: the difference is nanoradians),
    //rsun the Sun's. false where the nominal attitude is undefined (the Sun
    //on the satellite's radial, within a few 0.01 degrees of orbit noon or
    //midnight) and cycles is then left alone; the previous epoch's value is
    //kept for the arc's next epoch)
    bool at(const SatId &sat,int arc,const double rs[3],const double rr[3],const double rsun[3],double &cycles);
    //(forget every arc's last value: at the start of a day, or a new station)
    void reset(){prev_.clear();}
private:
    std::map<SatId,std::pair<int,double>> prev_; //(arc, that epoch's cycles)
};

}

#endif
