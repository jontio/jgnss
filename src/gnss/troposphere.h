#ifndef GNSS_TROPOSPHERE_H
#define GNSS_TROPOSPHERE_H

//Tropospheric delay (the same for code and carrier, and for every frequency)

namespace gnss {

//zenith delays (m) of a standard atmosphere (1013.25 hPa and 15 C at sea
//level, 70% humidity) at height h (m) from Saastamoinen. lat in degrees
void tropo_zenith_standard(double lat_deg,double h_m,double &zhd,double &zwd);

//Saastamoinen's zenith delays of a standard atmosphere mapped to the
//elevation with Black and Eisner's 1.001/sqrt(0.002001+sin^2 el). metres, 0
//for satellites below the horizon (the receiver uses tropo_delay_unb3m)
double tropo_delay(double lat_deg,double h_m,double elevation_deg);

//Chao's hydrostatic and wet mapping functions (used by the simulator so its
//troposphere isn't exactly the receiver's model)
double chao_dry_mapping(double elevation_deg);
double chao_wet_mapping(double elevation_deg);

//UNB3m (Leandro, Santos and Langley 2006): sea level pressure, temperature,
//humidity and lapse rates from a table by latitude and day of the year (so
//the delays follow the seasons), taken up to the height h (m) and made into
//zenith delays (m). doy is the day of the year (1..366, fractions allowed)
void tropo_zenith_unb3m(double lat_deg,double h_m,double doy,double &zhd,double &zwd);

//Niell's (1996) hydrostatic and wet mapping functions
void niell_mapping(double lat_deg,double h_m,double doy,double elevation_deg,double &mh,double &mw);

//the receiver's model: UNB3m's zenith delays mapped with Niell's functions.
//metres, 0 for satellites below the horizon
double tropo_delay_unb3m(double lat_deg,double h_m,double doy,double elevation_deg);

}

#endif
