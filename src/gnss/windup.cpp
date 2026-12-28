#include "windup.h"
#include "coords.h"
#include "types.h"

#include <algorithm>
#include <cmath>

namespace gnss {

static const double OMEGA_EARTH=7.2921151467e-5;//the Earth's rotation (rad/s), IS-GPS-200
static const double EARTH_RADIUS=6378137;//WGS84's equatorial radius (m), the shadow's

static double dot3(const double a[3],const double b[3])
{
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}

//c=a x b (c mustn't be a or b)
static void cross3(const double a[3],const double b[3],double c[3])
{
    c[0]=a[1]*b[2]-a[2]*b[1];
    c[1]=a[2]*b[0]-a[0]*b[2];
    c[2]=a[0]*b[1]-a[1]*b[0];
}

static bool unit3(const double a[3],double b[3])
{
    double r=std::sqrt(dot3(a,a));
    if(!(r>0))return false;
    for(int i=0;i<3;i++)b[i]=a[i]/r;
    return true;
}

//the inertial velocity in the ECEF axes of the moment: v+w x r
static void inertial_velocity(const double rs[3],const double vs[3],double vi[3])
{
    vi[0]=vs[0]-OMEGA_EARTH*rs[1];
    vi[1]=vs[1]+OMEGA_EARTH*rs[0];
    vi[2]=vs[2];
}

bool nominal_attitude(const double rs[3],const double rsun[3],double x[3],double y[3],double z[3])
{
    //Kouba 2009 (IGS products guide) 2.2.1, RTKLIB's windupcorr: z toward
    //the Earth's centre, e from the satellite to the Sun, y=z x e, x=y x z
    double minus_r[3]={-rs[0],-rs[1],-rs[2]};
    double to_sun[3]={rsun[0]-rs[0],rsun[1]-rs[1],rsun[2]-rs[2]};
    double e[3],zxe[3];
    if(!unit3(minus_r,z)||!unit3(to_sun,e))return false;
    cross3(z,e,zxe);
    //the Sun on the radial: y undefined (the sine of the Sun's angle to z)
    if(std::sqrt(dot3(zxe,zxe))<1e-12)return false;
    unit3(zxe,y);
    cross3(y,z,x);
    return true;
}

bool sun_orbit_angles(const double rs[3],const double vs[3],const double rsun[3],double &beta,double &mu)
{
    double vi[3],n[3],en[3],es[3],esun[3];
    inertial_velocity(rs,vs,vi);
    cross3(rs,vi,n);
    if(!unit3(n,en)||!unit3(rs,es)||!unit3(rsun,esun))return false;

    //beta: the Sun's elevation above the orbit plane. the direction is
    //Earth-to-Sun, not satellite-to-Sun: up to 0.01 degrees of parallax
    double sb=std::max(-1.0,std::min(1.0,dot3(esun,en)));
    beta=std::asin(sb);

    //mu: in the orbit plane, noon is the Sun's projection u and the motion
    //goes from u toward n x u, so the angle from noon is atan2(es.(n x u),es.u)
    double proj[3]={esun[0]-sb*en[0],esun[1]-sb*en[1],esun[2]-sb*en[2]};
    double u[3],v[3];
    if(!unit3(proj,u))return false;
    cross3(en,u,v);
    mu=std::atan2(dot3(es,v),dot3(es,u))+PI;
    if(mu>=2*PI)mu-=2*PI;
    if(mu<0)mu+=2*PI;
    return true;
}

bool attitude_turn(const double rs[3],const double vs[3],const double rsun[3],double max_yaw_rate,double margin,AttitudeTurn &turn)
{
    turn=AttitudeTurn();
    double beta,mu;
    if(!sun_orbit_angles(rs,vs,rsun,beta,mu))return false;
    turn.beta=beta;
    turn.mu=mu;

    //the orbit's angular rate |r x v|/r^2 (inertial v)
    double vi[3],h[3];
    inertial_velocity(rs,vs,vi);
    cross3(rs,vi,h);
    double r2=dot3(rs,rs);
    double r=std::sqrt(r2);
    turn.mu_rate=std::sqrt(dot3(h,h))/r2;

    //in the shadow now: on the night side and within the Earth's radius of
    //the Sun's line through the centre (RTKLIB's testeclipse; umbra only)
    double esun[3];
    unit3(rsun,esun);
    double cos_a=dot3(rs,esun)/r;
    if((cos_a<0)&&(r*std::sqrt(std::max(0.0,1-cos_a*cos_a))<EARTH_RADIUS))turn.shadow=true;

    //the shadow's half-width about midnight for a circular orbit: the
    //satellite's angle to the anti-Sun line has cos=cos(beta)cos(mu)
    double c=std::sqrt(std::max(0.0,1-(EARTH_RADIUS/r)*(EARTH_RADIUS/r)))/std::cos(beta);
    if(c<1)turn.shadow_half=std::acos(c);

    //a turn when the nominal yaw rate's peak, mu_rate/tan|beta|, is more
    //than the satellite's. the half-width D solves f(D)=0 with
    //f=2*R*D/mu_rate-pi+2*atan(tan|beta|/sin D): the yaw at R over the turn
    //equals the nominal yaw's change across it. f is convex, f(0)=0 and
    //f'(0)<0, so the root is the only positive one and f<0 left of it
    double tb=std::tan(std::fabs(beta));
    if((max_yaw_rate>0)&&(tb*max_yaw_rate<turn.mu_rate))
    {
        double lo=0,hi=PI/2;
        for(int it=0;it<60;it++)
        {
            double mid=(lo+hi)/2;
            double f=2*max_yaw_rate*mid/turn.mu_rate-PI+2*std::atan(tb/std::sin(mid));
            if(f<0)lo=mid;
            else hi=mid;
        }
        turn.turn_half=(lo+hi)/2;
    }

    double margin_angle=std::max(0.0,margin)*turn.mu_rate;
    double from_noon=std::fabs(mu-PI);
    double from_midnight=PI-from_noon;
    turn.noon=(turn.turn_half>0)&&(from_noon<turn.turn_half+margin_angle);
    double night=std::max(turn.turn_half,turn.shadow_half);
    turn.midnight=(night>0)&&(from_midnight<night+margin_angle);
    return true;
}

double phase_windup_dipoles(const double k[3],const double sx[3],const double sy[3],const double rx[3],const double ry[3])
{
    //Wu et al. 1993; Kouba 2009 5.1.2: the antennas' effective dipoles
    //D'=x'-k(k.x')-k x y' and D=x-k(k.x)+k x y, both square to k
    double ks[3],kr[3],ds[3],dr[3];
    cross3(k,sy,ks);
    cross3(k,ry,kr);
    double kxs=dot3(k,sx);
    double kxr=dot3(k,rx);
    for(int i=0;i<3;i++)
    {
        ds[i]=sx[i]-k[i]*kxs-ks[i];
        dr[i]=rx[i]-k[i]*kxr+kr[i];
    }
    //the angle from D' to D about k: sign(k.(D' x D))*acos(D'.D/|D'||D|) as
    //the references write it, here as one atan2 (D' x D is along k)
    double dsr[3];
    cross3(ds,dr,dsr);
    return std::atan2(dot3(k,dsr),dot3(ds,dr))/(2*PI);
}

//the receiver antenna's x and y at rr: level, north and west (see the header)
static void receiver_dipoles(const double rr[3],double rx[3],double ry[3])
{
    double lat,lon,h;
    ecef_to_lla(rr[0],rr[1],rr[2],lat,lon,h);
    lat*=PI/180;
    lon*=PI/180;
    double sp=std::sin(lat),cp=std::cos(lat),sl=std::sin(lon),cl=std::cos(lon);
    rx[0]=-sp*cl;rx[1]=-sp*sl;rx[2]=cp;    //north
    ry[0]=sl;ry[1]=-cl;ry[2]=0;            //west
}

double windup_cycles(const double rs[3],const double rr[3],const double sx[3],const double sy[3],double prev)
{
    double d[3]={rr[0]-rs[0],rr[1]-rs[1],rr[2]-rs[2]};
    double k[3];
    if(!unit3(d,k))return prev;

    double rx[3],ry[3];
    receiver_dipoles(rr,rx,ry);
    double ph=phase_windup_dipoles(k,sx,sy,rx,ry);

    //the branch nearest the previous value (RTKLIB's windupcorr)
    return ph+std::floor(prev-ph+0.5);
}

double windup_cycles_nominal(const double rs[3],const double rr[3],const double rsun[3],double prev)
{
    double x[3],y[3],z[3];
    if(!nominal_attitude(rs,rsun,x,y,z))return prev;
    return windup_cycles(rs,rr,x,y,prev);
}

}
