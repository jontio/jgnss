#ifndef GNSS_GUI_STAKEOUT_H
#define GNSS_GUI_STAKEOUT_H

//Staking out (the Navigate tab's arriving, close up): how near is "there",
//and how far the ground under the pole is from the point's height.
//
//Arriving is within the biggest of:
//  - with RTK fixed now: the stake-out tolerance (Settings, Survey: 20 mm by
//    default); else twice the position's own sigma now (5 m if it doesn't
//    say);
//  - the point's own accuracy as a target: none for a design point (typed:
//    exact), twice its sigma for a PPP result (5 mm at least), an RTK fixed
//    point's, and at least 0.1 m for a float one, 0.5 m code only, a metre
//    SBAS, standalone and dropped on the map;
//  - moving (from 0.3 m/s), 2 s at the speed.
//Or a distance typed (Arrive within). Until 8 December a typed point had a
//metre's floor: "you're there" 0.39 m from a peg with RTK fixed at 9 mm.
//
//Cut and fill: the point's height (of the mark) less the ground's under the
//pole (the antenna's less the pole's height, Settings, Survey), both put in
//one datum: positive, fill (raise the ground); negative, cut. In NZVD2016
//terms (heights.h) when the geoid's loaded: over a few metres its slope
//changes a difference by under 0.1 mm.

#include "points.h"

namespace stakeout {

//the target's own accuracy as one, m (0: exact), and what that is
double target_accuracy(const SurveyPoint &t,QString *what=nullptr);

struct Radius
{
    double r=0;
    QString why;
    bool tolerance=false;      //(the stake-out tolerance: RTK fixed now)
};
//(SET > 0: a distance typed; TOL the stake-out tolerance, m; SPEED m/s)
Radius arrive_radius(const Position &now,const SurveyPoint &t,double speed,double tol,double set);

struct CutFill
{
    bool ok=false;
    double fill=qQNaN();       //(the point's height less the ground's: + fill, - cut)
    QString why;               //(not ok: why)
    QString system;            //("NZVD2016", or "ellipsoidal" without the geoid)
};
CutFill cut_fill(const Position &now,const SurveyPoint &t,double pole);

//("CUT 0.118 m", "FILL 0.004 m", "ON GRADE" within half a mm)
QString cut_fill_text(double fill);

}

#endif
