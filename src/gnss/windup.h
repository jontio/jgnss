#ifndef GNSS_WINDUP_H
#define GNSS_WINDUP_H

namespace gnss {

//PPP's satellite attitude and carrier phase wind-up. vectors are ECEF in
//meters (velocities m/s) at one epoch, angles radians, wind-up cycles.
//
//the observation model calls, per satellite and epoch:
//
//  - the Sun's ECEF position at the epoch from the tides module's low
//    precision sun_moon_ecef(mjd_of_gps(week,tow),ut1_utc,sun,moon);
//  - windup_cycles_nominal(rs,rr,sun,prev) (or windup_cycles with ORBEX's
//    body axes where there is an ORBEX attitude file);
//  - prev is that satellite's wind-up at its previous epoch on this
//    receiver, within the same arc (0 when the arc starts).
//
//time enters only through the Sun's position and the satellite's products,
//so no time argument is needed once the Sun and the attitude frame are known.
//the Sun's accuracy matters only inside the noon and midnight turns, which
//attitude_turn finds for the caller to drop: 0.01 deg of Sun direction is
//otherwise about 5 micrometres of wind-up.

//nominal yaw-steering attitude (Kouba 2009, IGS products guide 2.2.1; as
//RTKLIB's windupcorr): the satellite body's unit axes. z toward the Earth's
//centre, y=z x e with e the unit vector from the satellite to the Sun, and
//x=y x z, which puts the Sun in the +x half (the IGS axes). rs the
//satellite's position, rsun the Sun's. false when the Sun is on the
//satellite's radial (beta 0 at orbit noon or midnight), where y is undefined.
//the velocity isn't needed: nominal yaw steering only keeps the panels' axis
//square to the Sun. this is the attitude the satellite follows while it can
//yaw fast enough; in the turns and the shadow it can't, so the caller must
//use attitude_turn (and ORBEX, once there is one) there
bool nominal_attitude(const double rs[3],const double rsun[3],double x[3],double y[3],double z[3]);

//the Sun's angles to the orbit: beta its elevation above the orbit plane
//(positive on the side of the orbit normal r x v), mu the orbit angle from
//orbit midnight (the point farthest from the Sun) in the direction of motion,
//in [0,2pi), noon at pi (Kouba 2009 GPS Solut 13:1-12; RTKLIB 2.4.3's
//sat_yaw has the same beta and mu, wrapped to [-pi/2,3pi/2)). vs is the
//ECEF velocity: the Earth's rotation w x r is added back to get the inertial
//orbit normal. the Sun's direction is taken from the Earth's centre, not the
//satellite: up to 0.01 degrees of parallax, well inside the turn margins.
//false if degenerate (zero vectors, beta at +-90 degrees)
bool sun_orbit_angles(const double rs[3],const double vs[3],const double rsun[3],double &beta,double &mu);

//when the nominal attitude can't be trusted, for dropping a satellite while
//it lasts: the Earth's shadow, and noon and midnight turns where the nominal
//yaw rate, mu_rate*tan(beta)*cos(mu)/(sin(mu)^2+tan(beta)^2) (Bar-Sever 1996;
//Kouba 2009), is more than the satellite can turn
struct AttitudeTurn
{
    double beta=0;          //rad, as sun_orbit_angles
    double mu=0;            //rad, from orbit midnight, [0,2pi)
    double mu_rate=0;       //the orbit's angular rate (rad/s)
    double turn_half=0;     //half the width in mu of a noon or midnight turn at the max yaw rate (rad), 0 when the satellite keeps up
    double shadow_half=0;   //half the width in mu of the Earth's shadow about midnight (rad), 0 outside the eclipse season
    bool shadow=false;      //in the Earth's shadow now (a cylinder, as RTKLIB's testeclipse)
    bool noon=false;        //within the noon turn, plus the margin
    bool midnight=false;    //within the midnight turn or the shadow, plus the margin
    bool irregular() const {return shadow||noon||midnight;}
};

//fills turn for a satellite at rs,vs (ECEF) with the Sun at rsun.
//max_yaw_rate the satellite's hardware yaw rate (rad/s): GPS IIR 0.20 deg/s,
//IIA 0.10-0.13 (Kouba 2009), IIF 0.11 (Dilssner 2010, Inside GNSS 5(6)).
//0.10 deg/s is a cautious value where the block's law isn't modelled; for
//Galileo it gives |beta|<4.1 degrees, as the FOC's own switch. the turn is
//taken symmetric about noon or midnight (Kouba's own turns are asymmetric;
//this is a drop window, not the attitude): the satellite turns at
//max_yaw_rate from where the nominal yaw is to where it will be
//(half-width D with 2*R*D/mu_rate = pi-2*atan(tan|beta|/sin D)). margin (s)
//is added to both ends of the turn and the shadow, for asymmetric turns and
//post-shadow recovery; the drop should hold while irregular() is true, and
//the caller should use 0.10 deg/s and a minute or two of margin when the
//block isn't known. the shadow is the umbra cylinder only (the penumbra is
//not modelled), and Block IIA's post-shadow recovery, up to 30 min (Kouba
//2011), needs a margin that long. false if the angles are degenerate (turn
//cleared): the caller must drop the satellite then too, and not read turn
bool attitude_turn(const double rs[3],const double vs[3],const double rsun[3],double max_yaw_rate,double margin,AttitudeTurn &turn);

//the wind-up's fraction in (-0.5,0.5] cycles from the two antennas' dipoles
//(Wu et al. 1993 Manuscr Geod 18:91-98; Kouba 2009 5.1.2): k the unit vector
//from the satellite to the receiver, sx,sy the satellite's body x and y,
//rx,ry the receiver antenna's x and y (each pair right-handed about its own
//boresight). D'=sx-k(k.sx)-k x sy, D=rx-k(k.rx)+k x ry and the result is
//the angle from D' to D about k over 2pi. turning either antenna by a about
//its own boresight changes it by -a/2pi. (atan2 returns 0 if a dipole
//vanishes, when the line of sight is along that antenna's -z: never for a
//satellite seen from the Earth, which is behind the satellite antenna's +z
//and in front of the receiver antenna's)
double phase_windup_dipoles(const double k[3],const double sx[3],const double sy[3],const double rx[3],const double ry[3]);

//the carrier phase wind-up in cycles to subtract from the measured carrier
//phase: the model's L = rho/lambda + ... + windup + N, as RTKLIB does
//(L-lambda*phw in meters). rs,rr the satellite's and receiver's positions
//(rs at transmission, in the frame of reception), sx,sy the satellite's body
//x and y axes (nominal_attitude's, or ORBEX's). the receiver antenna is
//taken level, its x north and y west, so that x,y,up is right-handed as the
//satellite's axes are (RTKLIB the same; with y east D would vanish at the
//zenith). most GNSS antennas are mounted this way; an antenna yaw would be a
//constant, absorbed by the ambiguity.
//
//prev is this satellite's previous value at this receiver, within the same
//arc: 0 at the arc's start, then what this function returned at the previous
//epoch. the result is the whole-cycle branch nearest prev (RTKLIB's
//windupcorr), so it stays continuous while the winding changes by under half
//a cycle between epochs; at an arc's start it is the principal value in
//(-0.5,0.5] and the arc's float ambiguity absorbs the rest. PPP's arcs split
//at every satellite pass, so the ambiguity absorbs the constant and the model
//needs only this continuous fractional wind-up. a change of over half a
//cycle between epochs (the nominal attitude's fast swing for very small beta,
//inside a turn the caller drops) breaks that assumption and the result slips
//a whole cycle
double windup_cycles(const double rs[3],const double rr[3],const double sx[3],const double sy[3],double prev);

//windup_cycles with the nominal yaw-steering attitude from the Sun's ECEF
//position at the observation time; prev back unchanged where the attitude is
//undefined (the Sun on the satellite's radial: beta 0 at orbit noon or
//midnight), where the satellite is inside a turn and should be dropped
double windup_cycles_nominal(const double rs[3],const double rr[3],const double rsun[3],double prev);

}

#endif
