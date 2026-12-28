#ifndef GNSS_NMEA_H
#define GNSS_NMEA_H

#include "types.h"

#include <cmath>
#include <string>
#include <vector>

namespace gnss {

//NMEA 0183 sentences (with checksum and CRLF) from a fix.
//gps_week/gps_tow are GPS time, leap_seconds is GPS-UTC (18 since 2017)
//height is above the WGS84 ellipsoid: the sentence has the altitude above
//mean sea level (EGM96, geoid_height_egm96) and the geoid separation
//quality: 1 a GPS fix, 2 differential (SBAS corrections, or a base's code:
//DGNSS), 4 RTK fixed, 5 RTK float; with corrections from a base, their age
//(s) and the base's station ID (NAN and -1 leave them empty).
//talker: GP (the --nmea file's, as it always was), GN (NMEA 4.11's for a
//position from more than one system: --nmea-tcp's)
std::string nmea_gga(int gps_week,double gps_tow,int leap_seconds,double lat,double lon,double height,int nsats,double hdop,int quality=1,double age=NAN,int station=-1,bool leap_second=false,const char *talker="GP");
//speed in knots and course in degrees true (NAN to leave course empty, speed 0);
//mode A autonomous, D differential, R RTK fixed, F RTK float. nav_status:
//NMEA 4.10's last field too, V (the receiver doesn't give a navigational
//status)
std::string nmea_rmc(int gps_week,double gps_tow,int leap_seconds,double lat,double lon,double speed_knots=NAN,double course_deg=NAN,char mode='A',bool leap_second=false,const char *talker="GP",bool nav_status=false);

//---- NMEA 4.11 (gnss_receiver --nmea-tcp, a phone's GIS app: QField reads
//GGA, RMC, GSA, GSV, GST and VTG; and --nmea-extra's file)

//the checksum'd sentence of a body ("GNGSA,A,3,..." without $ and *hh)
std::string nmea_finish(const std::string &body);

//a satellite as NMEA 4.11 numbers it: its system ID (1 GPS, 3 Galileo, 4
//BeiDou, 5 QZSS), its ID in that system (GPS 1-32, Galileo 1-36, BeiDou
//1-63, QZSS 1-10 for PRNs 193-202) and the talker its GSV goes under (GP,
//GA, GB, GQ). False: it has none
bool nmea_sat_number(const SatId &sat,int &system_id,int &id,const char *&talker);
//(an SBAS satellite: GPS's system, ID 33-64 for PRNs 120-151; false for
//152-158, which NMEA 4.11 doesn't number)
bool nmea_sbas_number(int prn,int &id);

//GST: the position's errors, 1-sigma: the error ellipse's semi-major and
//semi-minor axes and its orientation (degrees from true north, 0-180),
//and latitude's, longitude's and altitude's, all from sigma_enu (east,
//north and up, m) and cov_en (east's and north's covariance, m^2; 0 if not
//known). rms: the range residuals' rms (m), NAN leaves it empty
std::string nmea_gst(int gps_week,double gps_tow,int leap_seconds,double rms,const double sigma_enu[3],double cov_en,bool leap_second=false,const char *talker="GN");
//(the error ellipse of an east-north covariance: its semi-major and
//semi-minor axes' sigmas (m) and its orientation, degrees from north
//clockwise, 0 to 180)
void nmea_error_ellipse(double var_e,double var_n,double cov_en,double &major,double &minor,double &orientation);

//GSA: the satellites in the position from one system (NMEA 4.11 IDs, at
//most 12: nmea_sentences puts more in more sentences), the DOPs (NAN
//empty), and the system's ID (NMEA 4.11's last field; 0 or less: left out,
//as NMEA 4.0's). fix_type 1 none, 2 2D, 3 3D
std::string nmea_gsa(const std::vector<int> &ids,double pdop,double hdop,double vdop,int system_id,int fix_type=3,const char *talker="GN");

//a satellite in view for GSV: its NMEA 4.11 ID, elevation and azimuth
//(degrees) and C/N0 (dB-Hz; NAN: not tracked, empty)
struct NmeaSkySat
{
    int id=0;
    double el=NAN,az=NAN,cn0=NAN;
};
//GSV: one talker's satellites in view on one signal, four a sentence
//(as many as it takes, up to 9: 36 satellites, the rest left out); signal
//ID NMEA 4.11's (GPS and QZSS L1 C/A 1, QZSS L1C pilot 3, Galileo E1 B/C 7,
//BeiDou B1I 1 and B1C 3); -1 leaves it out (NMEA 4.0's). Nothing if none
std::string nmea_gsv(const char *talker,int signal_id,const std::vector<NmeaSkySat> &sats);

//VTG: course over ground (degrees true; NAN empty) and speed (m/s, given
//in knots and km/h); mode A autonomous, D differential (RTK's too)
std::string nmea_vtg(double course_deg,double speed_ms,char mode,const char *talker="GN");

//what a receiver gives out at a position (gnss_receiver --nmea-tcp's): its
//GGA's and RMC's fields as the --nmea file's, then the rest's
struct NmeaFix
{
    int gps_week=0;
    double gps_tow=NAN;         //(rounded to the hundredth, as the file's)
    int leap_seconds=18;
    bool leap_second=false;
    double lat=NAN,lon=NAN,height=NAN;//degrees, m above the ellipsoid
    int nsats=0;
    double hdop=NAN,vdop=NAN;
    int quality=1;
    double age=NAN;
    int station=-1;
    char mode='A';              //RMC's: A, D, R, F
    double speed_ms=NAN,course_deg=NAN;
    //GST's (sigma_enu NAN: no GST): 1-sigma east, north, up (m), east's
    //and north's covariance (m^2), the range residuals' rms (m, NAN empty)
    double sigma_enu[3]={NAN,NAN,NAN};
    double cov_en=0;
    double rms=NAN;
    //GSA's: the satellites in the position
    std::vector<SatId> used;
    //GSV's (sky false: no GSA or GSV with this one: once a second): the
    //satellites in view, each once, with the NMEA 4.11 signal its C/N0 is
    //from; an SBAS satellite by its PRN (sbas_prn, sat ignored)
    bool sky=false;
    struct Sat
    {
        SatId sat;
        int sbas_prn=0;
        int signal_id=1;
        double el=NAN,az=NAN,cn0=NAN;
    };
    std::vector<Sat> in_view;
};
//its sentences, NMEA 4.11: GNGGA, GNRMC, then (sky) a GNGSA for each system
//in the position and each system's GSV under its own talker, then GNGST
//(with sigmas) and GNVTG. In that order: QGIS's parser (QField's) starts
//its satellites again at the first GSA after a GGA or RMC
std::string nmea_sentences(const NmeaFix &f);

}

#endif
