#ifndef GNSS_GEOID_H
#define GNSS_GEOID_H

namespace gnss {

//The EGM96 geoid's height above the WGS84 ellipsoid (m) at a latitude and
//longitude (degrees): the "geoid separation" N. A GNSS height h is above the
//ellipsoid, a smooth surface; the height above mean sea level (the geoid) is
//h-N. N is within -107..85 m around the world (33.7 m in Auckland).
//
//From a 30 minute grid of NGA's EGM96 (gnss/egm96_data.cpp) with cubic
//convolution, which is within 0.075 m rms (1 m in the steepest mountains) of
//NGA's 15 minute grid, itself within 0.01 m of the full model at NGA's
//test points
double geoid_height_egm96(double lat_deg,double lon_deg);

}

#endif
