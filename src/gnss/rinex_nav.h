#ifndef GNSS_RINEX_NAV_H
#define GNSS_RINEX_NAV_H

#include "ephemeris.h"

#include <string>

namespace gnss {

//reads GPS ephemerides and the Klobuchar alpha/beta from a RINEX 2.x or 3.x
//navigation file (e.g. brdc2990.20n or BRDC00IGS_R_20202990000_01D_MN.rnx)
//into store. port of read_rinex_nav.m. returns false and sets error on failure
bool read_rinex_nav(const std::string &filename,EphemerisStore &store,std::string &error);

}

#endif
