#include "ocean_tide.h"
#include "coords.h"
#include "sun_moon.h"
#include "types.h"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <vector>

//Written from IERS Conventions (2010), IERS Technical Note 36, section 7.1.2
//and the IERS Conventions software: the astronomical arguments are those of
//HARDISP's TDFRPH.F (the six Doodson arguments from the Delaunay arguments of
//chapter 7) and the species phase shifts and the BLQ interpretation are those
//of its ADMINT.F. The nodal corrections are the standard 8-group
//Schureman/Doodson and Warburg factors. This is not IERS software and isn't
//distributed or endorsed by the IERS Conventions Center. How it differs from
//HARDISP.F: one C++ function instead of the Fortran programs; the 11 BLQ
//constituents are evaluated directly instead of being expanded to 342
//through the tidal admittance (a difference of a few mm); and the time is a
//UTC calendar date instead of its year/month/day/hour/minute/second inputs.

namespace gnss {

namespace {

const double DEG=PI/180;

//the BLQ order and each constituent's Doodson number: multipliers of the six
//arguments tau, s, h, p, N' and ps (HARDISP.F's IDT table)
const int BLQ_N=11;
const int DOODSON[BLQ_N][6]={
    {2, 0, 0, 0, 0, 0},//M2
    {2, 2,-2, 0, 0, 0},//S2
    {2,-1, 0, 1, 0, 0},//N2
    {2, 2, 0, 0, 0, 0},//K2
    {1, 1, 0, 0, 0, 0},//K1
    {1,-1, 0, 0, 0, 0},//O1
    {1, 1,-2, 0, 0, 0},//P1
    {1,-2, 0, 1, 0, 0},//Q1
    {0, 2, 0, 0, 0, 0},//MF
    {0, 1, 0,-1, 0, 0},//MM
    {0, 0, 2, 0, 0, 0}};//SSA

//the day number of a Gregorian date (Howard Hinnant's days_from_civil, as
//gps_time.cpp and bias_fetch.cpp have it), as a Modified Julian Date
double mjd_of_date(int y,int m,int d)
{
    y-=(m<=2);
    const int era=(y>=0?y:y-399)/400,yoe=y-era*400;
    const int doy=(153*(m+(m>2?-3:9))+2)/5+d-1;
    const int doe=yoe*365+yoe/4-yoe/100+doy;
    return era*146097.0+doe-719468+40587;
}

//TT-UTC in seconds (TAI-UTC + 32.184; TAI-UTC = GPS-UTC + 19)
double tt_minus_utc(double mjd_utc)
{
    int leap=0;
    for(int k=0;k<3;k++)leap=gps_utc_leap_seconds(mjd_utc+leap/86400.0);
    return 51.184+leap;
}

//the six Doodson arguments (degrees) and the longitude of the Moon's
//ascending node (degrees) at an MJD and day fraction of UTC. The Delaunay
//arguments F1..F5 and the conversion to Doodson's tau, s, h, p, N' and ps
//are TDFRPH.F's, with T in Julian centuries of TT from J2000
void doodsons(double mjd_utc,double day_fraction,double D[6],double &node_deg)
{
    const double T=(mjd_utc+day_fraction+tt_minus_utc(mjd_utc)/86400.0-51544.5)/36525;
    const double F1=134.9634025100+T*(477198.8675605000+T*(0.0088553333+T*(0.0000143431+T*(-0.0000000680))));//lunar perigee
    const double F2=357.5291091806+T*(35999.0502911389+T*(-0.0001536667+T*(0.0000000378+T*(-0.0000000032))));//solar anomaly
    const double F3=93.2720906200+T*(483202.0174577222+T*(-0.0035420000+T*(-0.0000002881+T*(0.0000000012))));//lunar latitude
    const double F4=297.8501954694+T*(445267.1114469445+T*(-0.0017696111+T*(0.0000018314+T*(-0.0000000088))));//lunar elongation
    const double F5=125.0445550100+T*(-1934.1362619722+T*(0.0020756111+T*(0.0000021394+T*(-0.0000000165))));//lunar node
    D[0]=360.0*day_fraction-F4;     //tau
    D[1]=F3+F5;                     //s
    D[2]=D[1]-F4;                   //h
    D[3]=D[1]-F1;                   //p
    D[4]=-F5;                       //N'
    D[5]=D[2]-F2;                   //ps
    node_deg=F5;
}

//the nodal correction: the amplitude factor f and the phase u (degrees) for
//each constituent, in the 8 groups of the standard model (Schureman 1958,
//"Manual of Harmonic Analysis and Prediction of Tides"; Doodson and Warburg
//1941, "Admiralty Manual of Tides"), from the Moon's ascending node N. The
//S2, P1 and SSA groups (the solar ones) have f=1 and u=0
void nodal(int j,double node_deg,double &f,double &u)
{
    const double N=node_deg*DEG;
    const double c1=std::cos(N),c2=std::cos(2*N),c3=std::cos(3*N);
    const double s1=std::sin(N),s2=std::sin(2*N),s3=std::sin(3*N);
    switch(j)
    {
    case 0: case 2://M2, N2
        f=1.0004-0.0373*c1+0.0002*c2;
        u=-2.14*s1;
        break;
    case 1: case 6: case 10://S2, P1, SSA
        f=1;u=0;
        break;
    case 3://K2
        f=1.0241+0.2863*c1+0.0083*c2-0.0015*c3;
        u=-17.74*s1+0.68*s2-0.04*s3;
        break;
    case 4://K1
        f=1.0060+0.1150*c1-0.0088*c2+0.0006*c3;
        u=-8.86*s1+0.68*s2-0.07*s3;
        break;
    case 5: case 7://O1, Q1
        f=1.0089+0.1871*c1-0.0147*c2+0.0014*c3;
        u=10.80*s1-1.34*s2+0.19*s3;
        break;
    case 8://MF
        f=1.043+0.414*c1;
        u=-23.7*s1+2.7*s2-0.4*s3;
        break;
    default://MM
        f=1.000-0.130*c1;
        u=0;
        break;
    }
}

//TDFRPH.F's phase is the tide-generating potential's; a BLQ phase lag refers
//to the equilibrium tide, which HARDISP's ADMINT.F gets by adding 180 deg for
//the long-period and 90 for the diurnal constituents AND, where the
//potential's Cartwright-Tayler-Edden amplitude (ADMINT's TAMP) is negative,
//another 180: O1, P1 and Q1 (-0.262, -0.122, -0.050) and the long-period MF,
//MM and SSA. Net, K1 +90, O1 P1 Q1 -90, and 0 for the semidiurnal and the
//long-period ones: exactly the IERS ARG.f's +-0.25 cycle (RTKLIB's
//tide_oload). Until 7 December 2026 the sign flip was missing, and those six
//constituents were 180 degrees out: 4.0 mm worst at Onsala against
//HARDISP's own test case, 0.5 mm with it
double species_shift(int j)
{
    static const double shift[BLQ_N]={0,0,0,0,90,-90,-90,-90,0,0,0};
    return shift[j];
}

std::string trim(const std::string &s)
{
    size_t a=0,b=s.size();
    while(a<b&&std::isspace((unsigned char)s[a]))a++;
    while(b>a&&std::isspace((unsigned char)s[b-1]))b--;
    return s.substr(a,b-a);
}

std::string lower(std::string s)
{
    for(char &c:s)c=(char)std::tolower((unsigned char)c);
    return s;
}

//a number as the BLQ files print them (Fortran's D exponent too)
bool parse_double(const std::string &tok,double &v)
{
    std::string t=tok;
    for(char &c:t)if(c=='D'||c=='d')c='E';
    char *end=nullptr;
    v=std::strtod(t.c_str(),&end);
    return end&&end!=t.c_str()&&*end=='\0';
}

//a station key: one word of letters, digits, '_' or '-'. BLQ station names
//are four characters (the IGS marker or a numeric code); longer words are a
//model label or other header text, not a station
bool plausible_name(const std::string &s)
{
    if(s.empty()||s.size()>4)return false;
    for(char c:s)
        if(!std::isalnum((unsigned char)c)&&c!='_'&&c!='-')return false;
    return true;
}

//a station header line: "$$ name, ... lon/lat: lon lat height". name is
//lowercased. has_position is false when the line has no lon/lat (the other
//"$$" comment lines). returns false when the line isn't a station header
bool header_station(const std::string &s,std::string &name,bool &has_position,
                    double &lon,double &lat,double &height)
{
    const size_t i=s.find("$$");
    if(i==std::string::npos)return false;
    size_t k=i+2;
    while(k<s.size()&&std::isspace((unsigned char)s[k]))k++;
    size_t e=k;
    while(e<s.size()&&s[e]!=','&&!std::isspace((unsigned char)s[e]))e++;
    if(e==k)return false;
    name=lower(s.substr(k,e-k));
    //(the longitude/latitude/height, when the line has them)
    const std::string ls=lower(s);
    const size_t p=ls.find("lon/lat:");
    if(p==std::string::npos)return true;
    std::istringstream in(s.substr(p+8));
    std::string a,b,c;
    if(!(in>>a>>b>>c))return false;
    double x,y,z;
    if(!parse_double(a,x)||!parse_double(b,y)||!parse_double(c,z))return false;
    has_position=true;
    lon=x;lat=y;height=z;
    return true;
}

}//namespace

bool BlqFile::load(const std::string &path,std::string &err)
{
    std::ifstream in(path);
    if(!in){err="cannot open "+path;return false;}

    stations.clear();
    BlqEntry cur;
    std::string cur_name;
    int rows=0;
    std::string line;
    while(std::getline(in,line))
    {
        if(!line.empty()&&line.back()=='\r')line.pop_back();
        const std::string s=trim(line);
        if(s.empty())continue;
        if(s.compare(0,2,"$$")==0)
        {
            //(a station header names the station when the key line didn't,
            //or confirms it; a different name starts a new one)
            std::string name;
            bool has_position=false;
            double lon=0,lat=0,height=0;
            //(only the "$$ name, ... lon/lat:" line names a station; the
            //other "$$" lines are comments, even though some start with a
            //word that looks like a name)
            if(header_station(s,name,has_position,lon,lat,height)&&has_position)
            {
                if(cur_name.empty()||name!=cur_name)
                {
                    cur_name=name;
                    cur=BlqEntry();
                    rows=0;
                }
                cur.has_position=true;
                cur.lon=lon;cur.lat=lat;cur.height=height;
            }
            continue;
        }

        //(the station key line, or one of the six numeric lines)
        std::vector<std::string> tok;
        {
            std::istringstream ss(s);
            std::string t;
            while(ss>>t)tok.push_back(t);
        }
        if(tok.size()==11)
        {
            double v[11];
            bool ok=true;
            for(int i=0;i<11;i++)ok=parse_double(tok[i],v[i])&&ok;
            if(ok)
            {
                if(cur_name.empty())continue;//(six bare lines with no station name)
                for(int j=0;j<11;j++)
                {
                    if(rows<3)cur.amp[rows][j]=v[j];
                    else cur.phase[rows-3][j]=v[j];
                }
                if(++rows==6)
                {
                    if(stations.find(cur_name)==stations.end())stations[cur_name]=cur;
                    rows=0;
                    cur=BlqEntry();
                }
                continue;
            }
        }
        if(tok.size()==1&&plausible_name(tok[0]))
        {
            const std::string name=lower(tok[0]);
            if(name!=cur_name)
            {
                cur_name=name;
                cur=BlqEntry();
                rows=0;
            }
            continue;
        }
        //(anything else is a header word or stray text: skip it)
    }

    if(stations.empty()){err="no BLQ stations in "+path;return false;}
    return true;
}

bool BlqFile::find(const std::string &name_lowercase,BlqEntry &out) const
{
    const std::map<std::string,BlqEntry>::const_iterator it=stations.find(lower(name_lowercase));
    if(it==stations.end())return false;
    out=it->second;
    return true;
}

bool ocean_tide(const double rx[3],int year,int month,int day,double seconds_of_day_utc,
                const BlqEntry &blq,double disp_ecef[3])
{
    return ocean_tide(rx,mjd_of_date(year,month,day)+seconds_of_day_utc/86400.0,blq,disp_ecef);
}

bool ocean_tide(const double rx[3],double mjd_utc,const BlqEntry &blq,double disp_ecef[3])
{
    disp_ecef[0]=disp_ecef[1]=disp_ecef[2]=0;
    const double r=std::sqrt(rx[0]*rx[0]+rx[1]*rx[1]+rx[2]*rx[2]);
    if(r<=0)return false;

    //(the local frame's geodetic latitude, longitude and height)
    double lat_deg,lon_deg,height;
    ecef_to_lla(rx[0],rx[1],rx[2],lat_deg,lon_deg,height);

    //(the day's 0h MJD and the day fraction, for the Doodson arguments)
    const double mjd0=std::floor(mjd_utc);
    const double day_fraction=mjd_utc-mjd0;
    double D[6],node_deg;
    doodsons(mjd0,day_fraction,D,node_deg);

    //(the displacement in the BLQ frame: up, west, south)
    double up=0,west=0,south=0;
    for(int j=0;j<BLQ_N;j++)
    {
        double V=0;
        for(int k=0;k<6;k++)V+=DOODSON[j][k]*D[k];
        V=std::fmod(V,360.0);
        if(V<0)V+=360.0;
        double f,u;
        nodal(j,node_deg,f,u);
        const double th=(V+species_shift(j)+u)*DEG;
        up+=f*blq.amp[0][j]*std::cos(th-blq.phase[0][j]*DEG);
        west+=f*blq.amp[1][j]*std::cos(th-blq.phase[1][j]*DEG);
        south+=f*blq.amp[2][j]*std::cos(th-blq.phase[2][j]*DEG);
    }

    //(west and south are the negative of east and north; then ECEF from the
    //station's ellipsoidal up, east and north)
    const double east=-west,north=-south;
    const double sl=std::sin(lat_deg*DEG),cl=std::cos(lat_deg*DEG);
    const double so=std::sin(lon_deg*DEG),co=std::cos(lon_deg*DEG);
    disp_ecef[0]=up*cl*co-east*so-north*sl*co;
    disp_ecef[1]=up*cl*so+east*co-north*sl*so;
    disp_ecef[2]=up*sl+north*cl;
    return true;
}

}
