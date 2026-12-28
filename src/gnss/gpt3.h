#ifndef GNSS_GPT3_H
#define GNSS_GPT3_H

//GPT3 (Landskron and Boehm 2018, "VMF3/GPT3: refined discrete and empirical
//troposphere mapping functions", J Geod 92:349-360): an empirical model of
//the troposphere on a 1x1 degree grid (gpt3_1.grd from
//https://vmf.geo.tuwien.ac.at/codes/, downloaded once). Each grid value is a
//mean plus annual and semi-annual cosine and sine terms. From it come the
//pressure, temperature and humidity at the site (for the zenith delays) and
//the "a" coefficients of the VMF3 mapping functions, whose b and c are
//VMF3's empirical spherical harmonic expansions.
//
//The formulas follow TU Wien's reference code (gpt3_1.f90/.m, vmf3_ht.f90/.m,
//saasthyd.f, asknewet.f), which is the definition of the model. Angles here
//are in degrees and heights in metres, as in troposphere.h; each quantity's
//unit is in its name.
//
//Beside UNB3m and Niell (troposphere.h), which stay as the fallback.

#include <string>
#include <utility>
#include <vector>

namespace gnss {

//the grid: 180x360 points at the centres of 1 degree cells. The file lists
//the latitudes from 89.5N southward, and in each row its longitudes from
//0.5E eastward; the second half of each row is printed as -179.5..-0.5
//(the same points as 180.5E..359.5E, which is how the model numbers them).
//62 values follow each latitude and longitude, in the file's columns (the
//GPT3_* columns below). Its values have 6 digits at most, so a float holds
//them; about 16 MB in all
const int GPT3_NPOINTS=180*360;
const int GPT3_NV=62;
struct Gpt3Grid
{
    std::vector<float> v;//[point*GPT3_NV+column], the file's columns after lat and lon, in its units
    bool loaded() const {return v.size()==(size_t)GPT3_NPOINTS*GPT3_NV;}
};

//the file's columns after latitude and longitude. Each seasonal quantity is
//5 values: the mean, then the annual cosine and sine, then the semi-annual
//cosine and sine (gpt3_1.f90's A0 A1 B1 A2 B2)
enum
{
    GPT3_P=0,      //pressure, Pa
    GPT3_T=5,      //temperature, K
    GPT3_Q=10,     //specific humidity, g/kg
    GPT3_DT=15,    //temperature lapse rate, mK/m
    GPT3_UNDU=20,  //geoid undulation, m
    GPT3_HS=21,    //the grid point's orthometric height, m
    GPT3_AH=22,    //ah*1000
    GPT3_AW=27,    //aw*1000
    GPT3_LAMBDA=32,//water vapour decrease factor
    GPT3_TM=37,    //mean temperature of the water vapour, K
    GPT3_GNH=42,   //hydrostatic north gradient, 1e-5 m
    GPT3_GEH=47,   //hydrostatic east gradient, 1e-5 m
    GPT3_GNW=52,   //wet north gradient, 1e-5 m
    GPT3_GEW=57    //wet east gradient, 1e-5 m
};

//load gpt3_1.grd (the plain text file, CRLF or LF). false (and the reason in
//error) if it can't be read or isn't the 1 degree GPT3 grid: every row's
//latitude and longitude are checked against where it should be
bool gpt3_load_grid(const std::string &path,Gpt3Grid &grid,std::string *error=nullptr);

//GPT3 at one place and time. Everything is for the site's ellipsoidal height
struct Gpt3Values
{
    double p_hpa=0;         //pressure
    double T_k=0;           //temperature (the reference code gives degrees C)
    double dT_k_per_m=0;    //temperature lapse rate, dT/dh: negative when it cools upward (the reference code gives K/km)
    double Tm_k=0;          //mean temperature of the water vapour
    double e_hpa=0;         //water vapour pressure
    double ah=0,aw=0;       //VMF3 hydrostatic and wet "a" coefficients (ah for zero height: use vmf3_mapping, which adds the height correction)
    double lambda=0;        //water vapour decrease factor (Askne and Nordius 1987)
    double undulation_m=0;  //geoid height above the ellipsoid (the grid's own geoid)
    double gn_h_m=0,ge_h_m=0;//hydrostatic north and east gradients
    double gn_w_m=0,ge_w_m=0;//wet north and east gradients
};

//GPT3 for mjd (Modified Julian Date, days; the time scale doesn't matter),
//latitude and longitude (degrees, ellipsoidal; any longitude) and the
//ellipsoidal height h_m. Bilinear interpolation between the 4 surrounding
//grid points, each first taken to the site's height; the nearest point
//within half a degree of the poles. seasonal=false leaves out the annual and
//semi-annual terms (the reference code's it=1). false if the grid isn't loaded
bool gpt3(const Gpt3Grid &grid,double mjd,double lat_deg,double lon_deg,double h_m,Gpt3Values &out,bool seasonal=true);

//VMF3 hydrostatic and wet mapping functions (vmf3_ht.f90) from GPT3's (or
//VMF3 grid) ah and aw, with VMF3's empirical b and c for the place and day,
//and Niell's (1996) height correction of the hydrostatic one for h_m.
//elevation in degrees (taken as at least 1 degree, as niell_mapping does)
void vmf3_mapping(double ah,double aw,double mjd,double lat_deg,double lon_deg,double h_m,double elevation_deg,double &mh,double &mw);

//the empirical b and c on their own (hydrostatic and wet), for tests and for
//VMF3 grid users
void vmf3_bc(double mjd,double lat_deg,double lon_deg,double &bh,double &bw,double &ch,double &cw);

//Saastamoinen's (1972) zenith hydrostatic delay (m) as refined by Davis et
//al. (1985), from the pressure at the site (hPa) (saasthyd.f)
double saastamoinen_zhd(double p_hpa,double lat_deg,double h_m);

//Askne and Nordius's (1987, eq. 22) zenith wet delay (m) from the water
//vapour pressure (hPa), its mean temperature (K) and decrease factor, all
//from GPT3 (asknewet.f). Only a first guess: the estimator solves for the wet delay
double askne_nordius_zwd(double e_hpa,double Tm_k,double lambda);

//Chen and Herring's (1997) gradient mapping function 1/(sin el tan el + c):
//the delay is mg*(gn*cos(az)+ge*sin(az)). c=0.0031 for the hydrostatic
//gradients and 0.0007 for the wet ones (0.0032 for the total)
double chen_herring_gradient_mapping(double elevation_deg,double c);

//day of the year (1 on 1 January at 0h, with the day's fraction) of an MJD,
//as GPT3 and VMF3 use it for their seasonal terms
double gpt3_day_of_year(double mjd);

//GPT3 at one site and time: what the estimator needs from one query, with
//the mapping functions that go with it
struct Gpt3Site
{
    //the place and time it was asked for
    double lat_deg=0,lon_deg=0,h_m=0,mjd=0;
    //GPT3's values there (pressure, temperature, humidity, a coefficients,
    //gradients)
    Gpt3Values v;
    //a priori zenith delays (m): hydrostatic from the pressure at the site
    //(Saastamoinen), wet from the model's humidity, mean temperature and
    //decrease factor (Askne and Nordius). The estimator estimates the wet
    //delay: zwd_m is only its first guess (about 0.1 m at sea level)
    double zhd_m=0,zwd_m=0;
    //VMF3 hydrostatic and wet mapping factors at elevation_deg (degrees),
    //with this site's height correction
    void mapping(double elevation_deg,double &mh,double &mw) const
    {
        vmf3_mapping(v.ah,v.aw,mjd,lat_deg,lon_deg,h_m,elevation_deg,mh,mw);
    }
};

//the model, loaded once and asked for any number of sites and times (the
//grid is 16 MB; once loaded one Gpt3Model can be shared between threads,
//at() only reads it)
//
//For the PPP estimator: pressure, temperature, humidity, the a coefficients
//and the a priori gradients are fixed by GPT3, and the hydrostatic zenith
//delay follows from the pressure, so none of them is a state. What is
//estimated is the wet zenith delay (a state mapped with the wet mapping
//factor) and the north and east gradients (states mapped with
//chen_herring_gradient_mapping). GPT3's gradients are the a priori values
//the estimated ones are added to
class Gpt3Model
{
public:
    //load gpt3_1.grd (path from a setting). false, and the reason in error,
    //if it can't be read or isn't the 1 degree GPT3 grid
    bool load(const std::string &path,std::string *error=nullptr);
    bool loaded() const {return grid_.loaded();}
    const Gpt3Grid &grid() const {return grid_;}
    //take a grid built elsewhere (a test's synthetic one, or one already
    //loaded by gpt3_load_grid); moves it in
    void set_grid(Gpt3Grid grid){grid_=std::move(grid);}
    //GPT3 at lat_deg, lon_deg and ellipsoidal height h_m (m) for mjd.
    //seasonal=false leaves out the annual and semi-annual terms. false if no
    //grid is loaded
    bool at(double lat_deg,double lon_deg,double h_m,double mjd,Gpt3Site &site,bool seasonal=true) const;
private:
    Gpt3Grid grid_;
};

}

#endif
