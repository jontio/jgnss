#ifndef GNSS_GUI_PPPPLOTGEOM_H
#define GNSS_GUI_PPPPLOTGEOM_H

//(the PPP plan plot's geometry, without a display, so it can be tested:
//the scale that shows the result's 2-sigma ellipse and a reference survey
//point within reach, and where a reference lies relative to the result.
//Metres and degrees; the plot's east is right and north is up.)

#include <algorithm>
#include <cmath>

namespace pppplotgeom {

//(1, 2 or 5 times a power of ten, for the grid. The epsilon keeps a target
//that lands on a boundary (6 x 0.05 / 3 is a hair over 0.1 in doubles) at
//the step it means)
inline double nice_step(double x)
{
    if(!(x>0)||!std::isfinite(x))return 0.01;
    const double p=std::pow(10.0,std::floor(std::log10(x)));
    const double m=x/p;
    const double eps=1e-9;
    return ((m<=1+eps)?1:((m<=2+eps)?2:((m<=5+eps)?5:10)))*p;
}

struct Scale
{
    double half=0.02;   //(m, the plot's half width)
    double step=0.01;   //(m, the grid's spacing)
};

//(the scale for a half width of at least WANT: a whole number of 1-2-5
//grid steps, about three of them, the grid never finer than a centimetre,
//so a millimetre-level solution shows a cm grid rather than a dot)
inline Scale scale_for(double want)
{
    double step=nice_step(want/3.0);
    if(step<0.01)step=0.01;
    const double half=std::ceil(want/step-1e-9)*step;
    return {half,step};
}

//(the ellipse's half width: 3 times the largest 2-sigma (so it has room),
//at least 1.5 cm)
inline double ellipse_want(double sigma_east,double sigma_north)
{
    double smax=std::max(sigma_east,sigma_north);
    if(!(smax>0)||!std::isfinite(smax))smax=0.0005;
    return std::max(6.0*smax,0.015);
}

inline Scale plan_scale(double sigma_east,double sigma_north)
{
    return scale_for(ellipse_want(sigma_east,sigma_north));
}

//(a reference survey point this near the result is drawn in the plot with
//it, the scale grown to hold both, the ellipse smaller (its sigmas are in
//the numbers); one further off is an arrow at the plot's edge with its
//distance. The user, 7 Dec: a reference 4 cm away on a plot of +-2 cm was
//only that arrow, read as "off the image")
constexpr double ref_in_plot_m=2.0;

inline bool ref_in_reach(double ref_east,double ref_north)
{
    return std::isfinite(ref_east)&&std::isfinite(ref_north)&&(std::hypot(ref_east,ref_north)<=ref_in_plot_m);
}

//(the scale with the reference at REF_EAST, REF_NORTH from the result (m)
//as well, when it's within reach: its larger coordinate and a quarter
//more, for its marker and name, if that's more than the ellipse wants)
inline Scale plan_scale(double sigma_east,double sigma_north,double ref_east,double ref_north)
{
    double want=ellipse_want(sigma_east,sigma_north);
    if(ref_in_reach(ref_east,ref_north))want=std::max(want,1.25*std::max(std::fabs(ref_east),std::fabs(ref_north)));
    return scale_for(want);
}

//(the plot square in a widget W by H pixels: its centre, and pixels a
//metre for a half width HALF; room around it for the grid's labels, and
//below it for the scale bar)
struct Frame
{
    double cx=0,cy=0,scale=1;
};
inline Frame frame(double w,double h,double half)
{
    const double footer=22,margin=24;
    const double ww=std::max(10.0,w-2*margin);
    const double hh=std::max(10.0,h-2*margin-footer);
    return {w/2.0,margin+hh/2.0,std::min(ww,hh)/(2*half)};
}

//(the direction of a point from the result: its distance, and its bearing
//in degrees from north (0=N, 90=E), 0 to 360)
inline double bearing_deg(double east,double north)
{
    double b=std::atan2(east,north)*180.0/3.14159265358979323846;
    if(b<0)b+=360.0;
    return b;
}

//(whether a point at east, north is outside the plot's half width)
inline bool off_plot(double east,double north,double half)
{
    return (std::fabs(east)>half)||(std::fabs(north)>half);
}

}

#endif
