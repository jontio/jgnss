#include "datums.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <limits>

namespace gnss {

namespace {

const double kPi=3.14159265358979323846;

std::string lower(std::string s)
{
    for(char &c:s)c=(char)std::tolower((unsigned char)c);
    return s;
}

std::string trimmed(const std::string &s)
{
    const size_t a=s.find_first_not_of(" \t\r\n");
    if(a==std::string::npos)return std::string();
    const size_t b=s.find_last_not_of(" \t\r\n");
    return s.substr(a,b-a+1);
}

}

// -------------------------------------------------------------- ellipsoids

const Ellipsoid &grs80_ellipsoid()
{
    static const Ellipsoid e{"GRS80",6378137.0,1/298.257222101};
    return e;
}

const Ellipsoid &wgs84_ellipsoid()
{
    static const Ellipsoid e{"WGS84",6378137.0,1/298.257223563};
    return e;
}

const Ellipsoid *ellipsoid_named(const std::string &name)
{
    const std::string n=lower(trimmed(name));
    if(n=="grs80")return &grs80_ellipsoid();
    if(n=="wgs84"||n=="wgs 84")return &wgs84_ellipsoid();
    return nullptr;
}

void ellipsoid_to_ecef(const Ellipsoid &e,double lat,double lon,double h,double xyz[3])
{
    const double a=e.a,b=e.a-e.a*e.f;
    const double clt=std::cos(lat*kPi/180),slt=std::sin(lat*kPi/180);
    const double cln=std::cos(lon*kPi/180),sln=std::sin(lon*kPi/180);
    const double bsac=std::hypot(b*slt,a*clt);
    const double p=a*a*clt/bsac+h*clt;
    xyz[0]=p*cln;
    xyz[1]=p*sln;
    xyz[2]=b*b*slt/bsac+h*slt;
}

void ellipsoid_from_ecef(const Ellipsoid &e,const double xyz[3],double &lat,double &lon,double &h)
{
    const double a=e.a,b=e.a-e.a*e.f,a2=a*a,b2=b*b;
    const double x=xyz[0],y=xyz[1],z=xyz[2];
    const double p=std::hypot(x,y);
    double lt=std::atan2(a2*z,b2*p);
    for(int i=0;i<20;i++)
    {
        const double lt0=lt;
        const double slt=std::sin(lt),clt=std::cos(lt);
        const double bsac=std::hypot(b*slt,a*clt);
        lt=std::atan2(z+slt*(a2-b2)/bsac,p);
        if(std::fabs(lt-lt0)<1e-14)break;
    }
    const double slt=std::sin(lt),clt=std::cos(lt);
    const double bsac=std::hypot(b*slt,a*clt);
    h=p*clt+z*slt-bsac;
    lat=lt*180/kPi;
    lon=std::atan2(y,x)*180/kPi;
}

// ---------------------------------------------------------- Helmert sets

namespace {

//(LINZ's table, "Transforming between ITRF and NZGD2000" (9 May 2017):
//each realisation to ITRF96 at 2000.0 and the rates, IERS signs; its
//ITRF2020 row is LINZ's python-linz-geodetic (LINZ/Geodetic/ITRF.py), which
//is IERS's ITRF2020 to ITRF2014 (-1.4 -0.9 1.4 mm, -0.42 ppb at 2015.0;
//rates 0.0 -0.1 0.2 mm/yr) brought to 2000.0 and added to the ITRF2014 row.
//These adopt the IGS's ITRF96-ITRF97 link (Soler and Snay 2004), not IERS's
//ITRF96 row: LINZ's ITRF96 is NZGD2000's own. Then IERS's own table from
//ITRF2020 to the past ITRFs at 2015.0 [IERS/IGN, Transfo-ITRF2020_TRFs.txt,
//"Transformation parameters from ITRF2020 to past ITRFs"; the same in EUREF
//Technical Note 1 (Altamimi and Collilieux, 4 March 2024), Appendix A],
//which says: "These parameters ... supersede all values published in the
//past IERS/ITRF documentations"; XS = X + T + [[D,-Rz,Ry],[Rz,D,-Rx],
//[-Ry,Rx,D]] X, X in ITRF2020, P(t) = P(2015.0) + rate (t - 2015.0))
const char *kLinz="LINZ, Transforming between ITRF and NZGD2000 (9 May 2017); ITRF2020 row: LINZ's python-linz-geodetic ITRF.py";
const char *kIers="IERS/IGN, Transformation parameters from ITRF2020 to past ITRFs (Transfo-ITRF2020_TRFs.txt); "
                  "EUREF Technical Note 1 (4 March 2024), Appendix A";
const std::vector<HelmertSet> kSets=
{
    {"linz:itrf2020>itrf96","itrf2020","itrf96",{5.0,4.59,-15.87,0.66901,-0.16508,0.26897,0.11984},
                                                {0.79,-0.70,-1.24,-0.07201,-0.01347,0.01514,0.01973},2000.0,kLinz},
    {"linz:itrf2014>itrf96","itrf2014","itrf96",{6.4,3.99,-14.27,1.08901,-0.16508,0.26897,0.11984},
                                                {0.79,-0.6,-1.44,-0.07201,-0.01347,0.01514,0.01973},2000.0,kLinz},
    {"linz:itrf2008>itrf96","itrf2008","itrf96",{4.8,2.09,-17.67,1.40901,-0.16508,0.26897,0.11984},
                                                {0.79,-0.6,-1.34,-0.10201,-0.01347,0.01514,0.01973},2000.0,kLinz},
    {"linz:itrf2005>itrf96","itrf2005","itrf96",{6.8,2.99,-12.97,0.46901,-0.16508,0.26897,0.11984},
                                                {0.49,-0.6,-1.34,-0.10201,-0.01347,0.01514,0.01973},2000.0,kLinz},
    {"linz:itrf2000>itrf96","itrf2000","itrf96",{6.7,3.79,-7.17,0.06901,-0.16508,0.26897,0.11984},
                                                {0.69,-0.7,0.46,-0.18201,-0.01347,0.01514,0.01973},2000.0,kLinz},
    {"linz:itrf97>itrf96","itrf97","itrf96",{0,-0.51,15.53,-1.51099,-0.16508,0.26897,0.05984},
                                            {0.69,-0.1,1.86,-0.19201,-0.01347,0.01514,-0.00027},2000.0,kLinz},
    {"linz:itrf96>itrf96","itrf96","itrf96",{0,0,0,0,0,0,0},{0,0,0,0,0,0,0},2000.0,kLinz},
    {"iers:itrf2020>itrf2014","itrf2020","itrf2014",{-1.4,-0.9,1.4,-0.42,0.00,0.00,0.00},
                                                    {0.0,-0.1,0.2,0.00,0.00,0.00,0.00},2015.0,kIers},
    {"iers:itrf2020>itrf2008","itrf2020","itrf2008",{0.2,1.0,3.3,-0.29,0.00,0.00,0.00},
                                                    {0.0,-0.1,0.1,0.03,0.00,0.00,0.00},2015.0,kIers},
    {"iers:itrf2020>itrf2005","itrf2020","itrf2005",{2.7,0.1,-1.4,0.65,0.00,0.00,0.00},
                                                    {0.3,-0.1,0.1,0.03,0.00,0.00,0.00},2015.0,kIers},
    {"iers:itrf2020>itrf2000","itrf2020","itrf2000",{-0.2,0.8,-34.2,2.25,0.00,0.00,0.00},
                                                    {0.1,0.0,-1.7,0.11,0.00,0.00,0.00},2015.0,kIers},
};

}

const std::vector<HelmertSet> &helmert_sets()
{
    return kSets;
}

const HelmertSet *helmert_set(const std::string &key)
{
    for(const HelmertSet &s:kSets)
        if(key==s.key)return &s;
    return nullptr;
}

//(X' = X + T + [[D,-Rz,Ry],[Rz,D,-Rx],[-Ry,Rx,D]] X with the parameters at
//the year, all negated when sign is -1: datum.cpp's arithmetic as it was,
//to the last bit)
void helmert_apply(const HelmertSet &s,double sign,const double x[3],double year,double out[3])
{
    const double mas=kPi/(180.0*3600.0)*1e-3;
    const double scale[7]={1e-3,1e-3,1e-3,1e-9,mas,mas,mas};
    double q[7];
    for(int i=0;i<7;i++)q[i]=sign*(s.p[i]+s.r[i]*(year-s.epoch))*scale[i];
    const double tx=q[0],ty=q[1],tz=q[2],d=q[3],rx=q[4],ry=q[5],rz=q[6];
    const double X=x[0],Y=x[1],Z=x[2];
    out[0]=X+tx+d*X-rz*Y+ry*Z;
    out[1]=Y+ty+rz*X+d*Y-rx*Z;
    out[2]=Z+tz-ry*X+rx*Y+d*Z;
}

// ------------------------------------------------- the plate motion model

namespace {

//(Altamimi, Metivier, Rebischung, Collilieux, Chanard and Barneoud,
//"ITRF2020 Plate Motion Model", Geophysical Research Letters 50(24),
//e2023GL106373, 2023, doi:10.1029/2023GL106373, Table 1 (the absolute
//rotation poles, mas/yr, and their 1-sigma; the sites each is from; the
//fit's WRMS east and north, mm/yr) and Table 2 (the origin rate bias,
//mm/yr). Transcribed from the paper (HAL hal-04371259); the table's own
//rate in degrees per million years is checked in the tests)
const std::vector<PlatePole> kPlates=
{
    {"AMUR","Amurian",3,{-0.131,-0.551,0.837},{0.009,0.014,0.015},0.17,0.18},
    {"ANTA","Antarctic",15,{-0.269,-0.312,0.678},{0.003,0.003,0.004},0.16,0.24},
    {"ARAB","Arabian",3,{1.129,-0.146,1.438},{0.025,0.027,0.016},0.15,0.11},
    {"AUST","Australian",118,{1.487,1.175,1.223},{0.003,0.003,0.003},0.19,0.17},
    {"CARB","Caribbean",5,{0.207,-1.422,0.726},{0.076,0.174,0.061},0.18,0.56},
    {"EURA","Eurasian",143,{-0.085,-0.519,0.753},{0.003,0.003,0.003},0.19,0.21},
    {"INDI","Indian",4,{1.137,0.013,1.444},{0.008,0.040,0.016},0.41,0.33},
    {"NAZC","Nazca",3,{-0.327,-1.561,1.605},{0.006,0.018,0.008},0.05,0.10},
    {"NOAM","North American",108,{0.045,-0.666,-0.098},{0.003,0.003,0.003},0.23,0.31},
    {"NUBI","Nubian",31,{0.090,-0.585,0.717},{0.003,0.003,0.004},0.18,0.21},
    {"PCFC","Pacific",20,{-0.404,1.021,-2.154},{0.003,0.003,0.004},0.32,0.30},
    {"SOAM","South American",59,{-0.261,-0.282,-0.157},{0.004,0.004,0.003},0.30,0.29},
    {"SOMA","Somalian",6,{-0.081,-0.719,0.864},{0.014,0.015,0.005},0.41,0.21},
};
const double kOrb[3]={0.37,0.35,0.74};
const double kOrbSigma[3]={0.08,0.10,0.09};

}

const std::vector<PlatePole> &pmm_plates()
{
    return kPlates;
}

const PlatePole *pmm_plate(const std::string &code)
{
    const std::string c=lower(trimmed(code));
    for(const PlatePole &p:kPlates)
        if(lower(p.code)==c)return &p;
    return nullptr;
}

const double *pmm_orb()
{
    return kOrb;
}

const double *pmm_orb_sigma()
{
    return kOrbSigma;
}

void pmm_velocity(const PlatePole &p,const double x[3],double v[3])
{
    //(w x X, rad/yr and m, plus the ORB in m/yr; then its horizontal part
    //alone: the vertical along the GRS80 normal there taken off)
    const double mas=kPi/(180.0*3600.0)*1e-3;
    const double w[3]={p.w[0]*mas,p.w[1]*mas,p.w[2]*mas};
    double t[3]={w[1]*x[2]-w[2]*x[1]+kOrb[0]*1e-3,
                 w[2]*x[0]-w[0]*x[2]+kOrb[1]*1e-3,
                 w[0]*x[1]-w[1]*x[0]+kOrb[2]*1e-3};
    double lat=0,lon=0,h=0;
    grs80_from_ecef(x,lat,lon,h);
    const double cl=std::cos(lat*kPi/180),sl=std::sin(lat*kPi/180);
    const double u[3]={cl*std::cos(lon*kPi/180),cl*std::sin(lon*kPi/180),sl};
    const double up=t[0]*u[0]+t[1]*u[1]+t[2]*u[2];
    for(int i=0;i<3;i++)v[i]=t[i]-up*u[i];
}

void pmm_fix(const PlatePole &p,const double x[3],double year,double year0,double out[3])
{
    double v[3];
    pmm_velocity(p,x,v);
    const double dt=year-year0;
    for(int i=0;i<3;i++)out[i]=x[i]-v[i]*dt;
}

void pmm_unfix(const PlatePole &p,const double x[3],double year,double year0,double out[3])
{
    double v[3];
    pmm_velocity(p,x,v);
    const double dt=year-year0;
    for(int i=0;i<3;i++)out[i]=x[i]+v[i]*dt;
}

// --------------------------------------------- transverse Mercator, UTM

namespace {

//(Krueger's series in n to the sixth order: Karney, "Transverse Mercator
//with an accuracy of a few nanometers", J. Geodesy 85, 2011. The GUI's
//NZTM2000 code as it was, its constants made parameters)
struct Kruger
{
    double e,n,A,alpha[7],beta[7];
    Kruger(double a,double f)
    {
        e=std::sqrt(f*(2-f));
        n=f/(2-f);
        const double n2=n*n,n3=n2*n,n4=n3*n,n5=n4*n,n6=n5*n;
        A=a/(1+n)*(1+n2/4+n4/64+n6/256);
        alpha[0]=beta[0]=0;
        alpha[1]=n/2-2*n2/3+5*n3/16+41*n4/180-127*n5/288+7891*n6/37800;
        alpha[2]=13*n2/48-3*n3/5+557*n4/1440+281*n5/630-1983433*n6/1935360;
        alpha[3]=61*n3/240-103*n4/140+15061*n5/26880+167603*n6/181440;
        alpha[4]=49561*n4/161280-179*n5/168+6601661*n6/7257600;
        alpha[5]=34729*n5/80640-3418889*n6/1995840;
        alpha[6]=212378941*n6/319334400;
        beta[1]=n/2-2*n2/3+37*n3/96-n4/360-81*n5/512+96199*n6/604800;
        beta[2]=n2/48+n3/15-437*n4/1440+46*n5/105-1118711*n6/3870720;
        beta[3]=17*n3/480-37*n4/840-209*n5/4480+5569*n6/90720;
        beta[4]=4397*n4/161280-11*n5/504-830251*n6/7257600;
        beta[5]=4583*n5/161280-108847*n6/3991680;
        beta[6]=20648693*n6/638668800;
    }
};

//(the series of the ellipsoids in use, made once each)
const Kruger &kruger(double a,double f)
{
    static const Kruger grs80(6378137.0,1/298.257222101);
    static const Kruger wgs84(6378137.0,1/298.257223563);
    if(a==6378137.0&&f==1/298.257222101)return grs80;
    if(a==6378137.0&&f==1/298.257223563)return wgs84;
    //(another ellipsoid: made again whenever it changes, on each thread)
    thread_local double oa=a,of=f;
    thread_local Kruger other(a,f);
    if(oa!=a||of!=f)
    {
        other=Kruger(a,f);
        oa=a;
        of=f;
    }
    return other;
}

}

void tm_forward(const TmParams &p,double lat,double lon,double &east,double &north)
{
    const Kruger &k=kruger(p.a,p.f);
    const double phi=lat*kPi/180,lam=(lon-p.lon0)*kPi/180;
    //(the conformal latitude's tangent)
    const double tau=std::tan(phi);
    const double sigma=std::sinh(k.e*std::atanh(k.e*tau/std::sqrt(1+tau*tau)));
    const double taup=tau*std::sqrt(1+sigma*sigma)-sigma*std::sqrt(1+tau*tau);
    const double xip=std::atan2(taup,std::cos(lam));
    const double etap=std::asinh(std::sin(lam)/std::sqrt(taup*taup+std::cos(lam)*std::cos(lam)));
    double xi=xip,eta=etap;
    for(int j=1;j<=6;j++)
    {
        xi+=k.alpha[j]*std::sin(2*j*xip)*std::cosh(2*j*etap);
        eta+=k.alpha[j]*std::cos(2*j*xip)*std::sinh(2*j*etap);
    }
    east=p.fe+p.k0*k.A*eta;
    north=p.fn+p.k0*k.A*xi;
}

void tm_inverse(const TmParams &p,double east,double north,double &lat,double &lon)
{
    const Kruger &k=kruger(p.a,p.f);
    const double xi=(north-p.fn)/(p.k0*k.A),eta=(east-p.fe)/(p.k0*k.A);
    double xip=xi,etap=eta;
    for(int j=1;j<=6;j++)
    {
        xip-=k.beta[j]*std::sin(2*j*xi)*std::cosh(2*j*eta);
        etap-=k.beta[j]*std::cos(2*j*xi)*std::sinh(2*j*eta);
    }
    const double taup=std::sin(xip)/std::sqrt(std::sinh(etap)*std::sinh(etap)+std::cos(xip)*std::cos(xip));
    const double lam=std::atan2(std::sinh(etap),std::cos(xip));
    //(the latitude's tangent from the conformal one's, by Newton: Karney's)
    const double e2=k.e*k.e;
    double tau=taup;
    for(int i=0;i<10;i++)
    {
        const double s1=std::sqrt(1+tau*tau);
        const double sigma=std::sinh(k.e*std::atanh(k.e*tau/s1));
        const double tp=tau*std::sqrt(1+sigma*sigma)-sigma*s1;
        const double d=(taup-tp)/std::sqrt(1+tp*tp)*(1+(1-e2)*tau*tau)/((1-e2)*s1);
        tau+=d;
        if(std::fabs(d)<1e-15)break;
    }
    lat=std::atan(tau)*180/kPi;
    lon=p.lon0+lam*180/kPi;
}

int utm_zone(double lat,double lon)
{
    if(!std::isfinite(lat)||!std::isfinite(lon)||lat<-80.0||lat>=84.0)return 0;
    double x=std::fmod(lon+180.0,360.0);
    if(x<0)x+=360.0;
    int zone=(int)std::floor(x/6.0)+1;
    if(zone>60)zone=60;
    const double l=x-180.0;
    //(Norway's 32V, and Svalbard's 31X 33X 35X 37X)
    if(lat>=56.0&&lat<64.0&&l>=3.0&&l<12.0)zone=32;
    if(lat>=72.0&&l>=0.0&&l<42.0)
    {
        if(l<9.0)zone=31;
        else if(l<21.0)zone=33;
        else if(l<33.0)zone=35;
        else zone=37;
    }
    return zone;
}

TmParams utm_params(const Ellipsoid &e,int zone,bool south)
{
    TmParams p;
    p.a=e.a;
    p.f=e.f;
    p.lon0=(zone-1)*6.0-180.0+3.0;
    p.k0=0.9996;
    p.fe=500000.0;
    p.fn=south?10000000.0:0.0;
    return p;
}

bool utm_forward(const Ellipsoid &e,double lat,double lon,int &zone,bool &south,double &east,double &north,std::string *why)
{
    zone=utm_zone(lat,lon);
    if(zone==0)
    {
        if(why)*why="UTM covers 80 S to 84 N (UPS is the poles')";
        return false;
    }
    south=(lat<0);
    tm_forward(utm_params(e,zone,south),lat,lon,east,north);
    return true;
}

void utm_inverse(const Ellipsoid &e,int zone,bool south,double east,double north,double &lat,double &lon)
{
    tm_inverse(utm_params(e,zone,south),east,north,lat,lon);
    if(lon>180.0)lon-=360.0;
    if(lon<-180.0)lon+=360.0;
}

// ------------------------------------------------------------- regions

bool datum_boxes_cover(const std::vector<DatumBox> &boxes,double lat,double lon)
{
    if(!std::isfinite(lat)||!std::isfinite(lon))return false;
    if(boxes.empty())return true;
    double x=std::fmod(lon,360.0);
    if(x<0)x+=360.0;
    for(const DatumBox &b:boxes)
    {
        if(!((lat>=b.south)&&(lat<=b.north)))continue;
        for(const double y:{x,x-360.0,x+360.0})
            if((y>=b.west)&&(y<=b.east))return true;
    }
    return false;
}

// ------------------------------------------------------------ catalogue

namespace {

const char *kLinzAttribution="(c) Land Information New Zealand (LINZ)";
//(LINZ's deformation model's region: its grids that are undefined outside
//themselves, nzgd2000_region's box)
const DatumBox kNzBox{-58.0,-25.0,158.0,194.0};
const char *kNzText="New Zealand (LINZ's deformation model: 158 to 194 E, 25 to 58 S)";

std::vector<DatumDef> make_datums()
{
    std::vector<DatumDef> v;
    {
        DatumDef d;
        d.key="nzgd2000";
        d.name="NZGD2000";
        d.aliases={"NZGD 2000","EPSG:4167","EPSG:4959"};
        d.agency="Land Information New Zealand (LINZ)";
        d.method="LINZ's: ITRF2020 to ITRF96 by LINZ's table (the IGS's ITRF96-ITRF97 link), then the NZGD2000 deformation "
                 "model subtracted at the ITRF96 position [LINZ, Transforming between ITRF and NZGD2000, 2017]";
        d.licence="CC BY 4.0";
        d.attribution=kLinzAttribution;
        d.kind=DatumKind::Static;
        d.epoch=2000.0;
        d.ellipsoid="GRS80";
        d.region={kNzBox};
        d.region_text=kNzText;
        d.chain={{DatumStepKind::Helmert,"linz:itrf2020>itrf96"},{DatumStepKind::Deformation,"nzgd2000-model"}};
        d.files={"nzgd2000-model"};
        v.push_back(d);
    }
    {
        DatumDef d;
        d.key="itrf2020";
        d.name="ITRF2020";
        d.aliases={"IGS20","IGb20","IGc20","ITRF 2020","2020"};
        d.agency="IERS";
        d.method="the frame itself (the IGS's IGS20, IGb20 and IGc20 are it)";
        d.kind=DatumKind::Dynamic;
        d.ellipsoid="GRS80";
        v.push_back(d);
    }
    {
        DatumDef d;
        d.key="wgs84";
        d.name="WGS84";
        d.aliases={"WGS 84","WGS-84","EPSG:4326","EPSG:4979"};
        d.agency="NGA";
        d.method="taken as ITRF2020, which WGS84's realisations (G1762, G2139, G2296) follow within a few cm";
        d.kind=DatumKind::Dynamic;
        d.ellipsoid="WGS84";
        d.note="WGS84 is taken as ITRF2020 (within a few cm)";
        v.push_back(d);
    }
    {
        DatumDef d;
        d.key="itrf2014";
        d.name="ITRF2014";
        d.aliases={"IGS14","IGb14","ITRF 2014","2014"};
        d.agency="IERS";
        d.method="IERS's ITRF2020 to ITRF2014, through ITRF96 by LINZ's two rows (which compose to IERS's row to 2 nm)";
        d.kind=DatumKind::Dynamic;
        d.ellipsoid="GRS80";
        d.chain={{DatumStepKind::Helmert,"linz:itrf2020>itrf96"},{DatumStepKind::HelmertInverse,"linz:itrf2014>itrf96"}};
        v.push_back(d);
    }
    for(const char *y:{"2008","2005","2000"})
    {
        DatumDef d;
        d.key=std::string("itrf")+y;
        d.name=std::string("ITRF")+y;
        d.aliases={std::string("ITRF ")+y,y};
        if(std::string(y)=="2008")d.aliases.push_back("IGS08");
        if(std::string(y)=="2008")d.aliases.push_back("IGb08");
        if(std::string(y)=="2005")d.aliases.push_back("IGS05");
        d.agency="IERS";
        d.method=std::string("IERS's ITRF2020 to ITRF")+y+" (14 parameters at 2015.0)";
        d.kind=DatumKind::Dynamic;
        d.ellipsoid="GRS80";
        d.chain={{DatumStepKind::Helmert,std::string("iers:itrf2020>itrf")+y}};
        v.push_back(d);
    }
    for(const PlatePole &p:pmm_plates())
    {
        DatumDef d;
        d.key="itrf2020-pmm-"+lower(p.code);
        d.name=std::string("ITRF2020 fixed to the ")+p.name+" plate (2020.0)";
        d.aliases={std::string("plate:")+p.code,std::string("pmm:")+p.code};
        d.agency="IERS/IGN (ITRF2020-PMM)";
        d.method=std::string("ITRF2020 at its epoch less the ")+p.name+" plate's motion since 2020.0: its rotation pole "+
                 "and the origin rate bias, horizontal [Altamimi et al., ITRF2020 Plate Motion Model, GRL 2023]";
        d.kind=DatumKind::PlateFixed;
        d.epoch=2020.0;
        d.ellipsoid="GRS80";
        d.chain={{DatumStepKind::Plate,p.code}};
        d.plate=p.code;
        d.note="rigid plate assumed (ITRF2020-PMM: about 0.25 mm/yr on the plate's stable interior; where the ground "
               "deforms, as across New Zealand, positions drift by cm a year)";
        v.push_back(d);
    }
    return v;
}

const std::vector<DatumDef> &catalog()
{
    static const std::vector<DatumDef> v=make_datums();
    return v;
}

double region_area(const std::vector<DatumBox> &r)
{
    if(r.empty())return std::numeric_limits<double>::infinity();
    double a=0;
    for(const DatumBox &b:r)a+=(b.north-b.south)*(b.east-b.west);
    return a;
}

}

const std::vector<DatumDef> &datum_catalog()
{
    return catalog();
}

const DatumDef *datum_find(const std::string &key)
{
    const std::string k=lower(trimmed(key));
    if(k.empty())return nullptr;
    for(const DatumDef &d:catalog())
    {
        if(d.key==k||lower(d.name)==k)return &d;
        for(const std::string &a:d.aliases)
            if(lower(a)==k)return &d;
    }
    return nullptr;
}

bool datum_covers(const DatumDef &d,double lat,double lon)
{
    return datum_boxes_cover(d.region,lat,lon);
}

std::vector<const DatumDef*> datums_at(double lat,double lon)
{
    std::vector<const DatumDef*> v;
    for(const DatumDef &d:catalog())
        if(datum_covers(d,lat,lon))v.push_back(&d);
    std::stable_sort(v.begin(),v.end(),[](const DatumDef *a,const DatumDef *b){return region_area(a->region)<region_area(b->region);});
    return v;
}

const std::vector<HeightDef> &height_catalog()
{
    static const std::vector<HeightDef> v=[]
    {
        std::vector<HeightDef> h;
        HeightDef nz;
        nz.key="nzvd2016";
        nz.name="NZVD2016";
        nz.datum="nzgd2000";
        nz.file="nzgeoid2016";
        nz.interpolation="bilinear";
        nz.region={{-60.0,-25.0,160.0,190.0}};
        nz.region_text="NZGeoid2016's grid: 160 to 190 E, 25 to 60 S";
        nz.licence="CC BY 4.0";
        nz.attribution=kLinzAttribution;
        h.push_back(nz);
        HeightDef eg;
        eg.key="egm2008";
        eg.name="EGM2008";
        eg.datum="wgs84";
        eg.file="egm2008";
        eg.interpolation="bilinear";
        eg.region_text="everywhere";
        eg.licence="public domain (NGA); the PROJ CDN's grid";
        eg.attribution="NGA's EGM2008, as the PROJ project's us_nga_egm08_25.tif";
        h.push_back(eg);
        return h;
    }();
    return v;
}

const HeightDef *height_find(const std::string &key)
{
    const std::string k=lower(trimmed(key));
    for(const HeightDef &h:height_catalog())
        if(h.key==k||lower(h.name)==k)return &h;
    return nullptr;
}

const std::vector<GridDef> &grid_catalog()
{
    static const std::vector<GridDef> v=[]
    {
        std::vector<GridDef> g;
        GridDef nz;
        nz.key="nztm2000";
        nz.name="NZTM2000";
        nz.datum="nzgd2000";
        nz.zones=false;
        //(GRS80, central meridian 173 E, scale 0.9996, false easting
        //1,600,000 m and northing 10,000,000 m: LINZ's NZGD2000 standard)
        nz.tm={6378137.0,1/298.257222101,173.0,0.9996,1600000.0,10000000.0};
        nz.region={kNzBox};
        nz.region_text=kNzText;
        g.push_back(nz);
        GridDef utm;
        utm.key="utm";
        utm.name="UTM";
        utm.datum="wgs84";
        utm.zones=true;
        utm.region={{-80.0,84.0,-180.0,180.0}};
        utm.region_text="80 S to 84 N";
        g.push_back(utm);
        return g;
    }();
    return v;
}

const GridDef *grid_find(const std::string &key)
{
    const std::string k=lower(trimmed(key));
    for(const GridDef &g:grid_catalog())
        if(g.key==k)return &g;
    return nullptr;
}

const std::vector<DatumFileDef> &datum_file_catalog()
{
    static const std::vector<DatumFileDef> v=[]
    {
        std::vector<DatumFileDef> f;
        f.push_back({"nzgd2000-model","DEFMODEL","","linz-defmodel","LINZ's NZGD2000 deformation model","CC BY 4.0",
                     kLinzAttribution,8000166});
        f.push_back({"nzgeoid2016","GEOID","","sideris","LINZ's NZGeoid2016 (Sideris format)","CC BY 4.0",
                     kLinzAttribution,15000000});
        f.push_back({"egm2008","GRID","us_nga_egm08_25.tif","geotiff","EGM2008's geoid heights, a 2.5' grid (NGA's model; the PROJ CDN's file)",
                     "public domain","NGA (EGM2008); PROJ (the GeoTIFF)",80585622});
        return f;
    }();
    return v;
}

const DatumFileDef *datum_file_find(const std::string &id)
{
    for(const DatumFileDef &f:datum_file_catalog())
        if(f.id==id)return &f;
    return nullptr;
}

const std::vector<DatumView> &datum_views()
{
    static const std::vector<DatumView> v=[]
    {
        std::vector<DatumView> w=
        {
            {"nzgd2000","nzgd2000","fixed","","","NZGD2000"},
            {"nztm2000","nzgd2000","fixed","nztm2000","","NZTM2000 (northing, easting)"},
            {"itrf2020-own","itrf2020","own","","","ITRF2020 at its own epoch"},
            {"itrf2020-today","itrf2020","today","","","ITRF2020 as at today"},
            {"wgs84","wgs84","today","","","WGS84 now (ITRF2020 as at today)"},
            {"itrf2014-today","itrf2014","today","","","ITRF2014 as at today"},
            {"itrf2008-today","itrf2008","today","","","ITRF2008 as at today"},
            {"itrf2005-today","itrf2005","today","","","ITRF2005 as at today"},
            {"itrf2000-today","itrf2000","today","","","ITRF2000 as at today"},
            {"utm","wgs84","today","utm","","WGS84 now in UTM (northing, easting; the zone by longitude)"},
        };
        for(const PlatePole &p:pmm_plates())
            w.push_back({"plate-"+lower(p.code),"itrf2020-pmm-"+lower(p.code),"fixed","","plates",
                         std::string("ITRF2020 fixed to the ")+p.name+" plate (2020.0)"});
        return w;
    }();
    return v;
}

const DatumView *datum_view_find(const std::string &key)
{
    for(const DatumView &v:datum_views())
        if(v.key==key)return &v;
    return nullptr;
}

bool datum_view_covers(const DatumView &v,double lat,double lon,std::string *why)
{
    const DatumDef *d=datum_find(v.datum);
    if(d&&!datum_covers(*d,lat,lon))
    {
        if(why)*why=d->name+" is for "+d->region_text+" alone: this place is outside it";
        return false;
    }
    if(!v.grid.empty())
    {
        const GridDef *g=grid_find(v.grid);
        if(g&&!datum_boxes_cover(g->region,lat,lon))
        {
            if(why)*why=g->name+" covers "+g->region_text+": this place is outside it";
            return false;
        }
    }
    return true;
}

// ------------------------------------------------------------- geoids

bool GeoTiffGeoid::load(const std::string &path,std::string &err)
{
    samples_.clear();
    use_.clear();
    if(!tiff_.open(path,err))return false;
    const std::string type=tiff_.metadata("TYPE");
    if(!type.empty()&&type!="VERTICAL_OFFSET_GEOGRAPHIC_TO_VERTICAL")
    {
        err=tiff_.name()+" isn't a geoid grid (its TYPE is "+type+")";
        return false;
    }
    //(each grid's sample, as PROJ's vertical grids find it: the last one
    //described as a height offset, else the one before's (the first
    //sample to begin with); a grid whose samples are described, none so,
    //is passed over, or refused if it's the first)
    int idx=0;
    const std::vector<GeoTiffGrid> &gs=tiff_.grids();
    for(size_t i=0;i<gs.size();i++)
    {
        const GeoTiffGrid &g=gs[i];
        bool described=false,shift=false;
        for(int s=0;s<g.samples;s++)
        {
            const std::string d=lower(g.sample_description[(size_t)s]);
            if(!d.empty())described=true;
            if(d=="geoid_undulation"||d=="vertical_offset"||d=="hydroid_height"||d=="ellipsoidal_height_offset")
            {
                idx=s;
                shift=true;
            }
        }
        if(described&&!shift)
        {
            if(i==0)
            {
                err=tiff_.name()+"'s samples are described, none as a height offset "
                    "(geoid_undulation, vertical_offset, hydroid_height or ellipsoidal_height_offset)";
                samples_.clear();
                use_.clear();
                return false;
            }
            samples_.push_back(0);
            use_.push_back(0);
            continue;
        }
        if(idx>=g.samples)
        {
            err=tiff_.name()+": grid "+std::to_string(i)+" has no sample "+std::to_string(idx);
            samples_.clear();
            use_.clear();
            return false;
        }
        samples_.push_back(idx);
        use_.push_back(1);
    }
    return true;
}

int GeoTiffGeoid::sample() const
{
    return samples_.empty()?0:samples_.front();
}

DatumExtent GeoTiffGeoid::extent() const
{
    DatumExtent e;
    bool any=false;
    const std::vector<GeoTiffGrid> &gs=tiff_.grids();
    for(size_t i=0;i<gs.size();i++)
    {
        if(i>=use_.size()||!use_[i])continue;
        const GeoTiffGrid &g=gs[i];
        const double w=g.west(),ea=g.global_lon()?g.west()+360.0:g.east();
        if(!any){e.min_lon=w;e.max_lon=ea;e.min_lat=g.south();e.max_lat=g.north();any=true;continue;}
        e.min_lon=std::min(e.min_lon,w);
        e.max_lon=std::max(e.max_lon,ea);
        e.min_lat=std::min(e.min_lat,g.south());
        e.max_lat=std::max(e.max_lat,g.north());
    }
    return e;
}

bool GeoTiffGeoid::undulation(double lat,double lon,double &n) const
{
    n=std::numeric_limits<double>::quiet_NaN();
    if(!std::isfinite(lat)||!std::isfinite(lon))return false;
    const int gi=tiff_.grid_at(lat,lon,&use_);
    if(gi<0)return false;
    return tiff_.bilinear_in(gi,lat,lon,samples_[(size_t)gi],n);
}

std::unique_ptr<GeoidSurface> geoid_for_format(const std::string &format)
{
    if(format=="sideris")return std::unique_ptr<GeoidSurface>(new GeoidGrid);
    if(format=="geotiff")return std::unique_ptr<GeoidSurface>(new GeoTiffGeoid);
    return nullptr;
}

// -------------------------------------------------------------- the engine

void DatumEngine::set_model(const std::string &file_id,const DeformationModel *m)
{
    for(auto &x:models_)
        if(x.first==file_id)
        {
            x.second=m;
            return;
        }
    models_.push_back({file_id,m});
}

void DatumEngine::set_geoid(const std::string &file_id,const GeoidSurface *g)
{
    for(auto &x:geoids_)
        if(x.first==file_id)
        {
            x.second=g;
            return;
        }
    geoids_.push_back({file_id,g});
}

const DeformationModel *DatumEngine::model(const std::string &file_id) const
{
    for(const auto &x:models_)
        if(x.first==file_id)return x.second;
    return nullptr;
}

const GeoidSurface *DatumEngine::geoid(const std::string &file_id) const
{
    for(const auto &x:geoids_)
        if(x.first==file_id)return x.second;
    return nullptr;
}

bool DatumEngine::to_datum(const DatumDef &d,const double xyz[3],double mjd,DatumCoords &out,std::string *why,
                           bool want_parts) const
{
    out.geodetic=false;
    out.enu[0]=out.enu[1]=out.enu[2]=0;
    out.parts.clear();
    double x[3]={xyz[0],xyz[1],xyz[2]};
    const double year=datum_decimal_year(mjd);
    for(const DatumStep &s:d.chain)
    {
        if(out.geodetic)
        {
            if(why)*why=d.key+": a step after the deformation model";
            return false;
        }
        switch(s.kind)
        {
        case DatumStepKind::Helmert:
        case DatumStepKind::HelmertInverse:
        {
            const HelmertSet *h=helmert_set(s.arg);
            if(!h)
            {
                if(why)*why="no transformation "+s.arg;
                return false;
            }
            double o[3];
            helmert_apply(*h,(s.kind==DatumStepKind::Helmert)?1.0:-1.0,x,year,o);
            x[0]=o[0];
            x[1]=o[1];
            x[2]=o[2];
            break;
        }
        case DatumStepKind::Plate:
        {
            const PlatePole *p=pmm_plate(s.arg);
            if(!p)
            {
                if(why)*why="no plate "+s.arg+" in ITRF2020-PMM";
                return false;
            }
            double o[3];
            pmm_fix(*p,x,year,d.epoch,o);
            x[0]=o[0];
            x[1]=o[1];
            x[2]=o[2];
            break;
        }
        case DatumStepKind::Deformation:
        {
            const DeformationModel *m=model(s.arg);
            if(!m)
            {
                if(why)*why="no deformation model";
                return false;
            }
            //(LINZ's: at the ITRF96 longitude and latitude, the east and
            //north turned to degrees with the metres per degree on the
            //ellipsoid (height 0), subtracted)
            double lat=0,lon=0,h=0;
            grs80_from_ecef(x,lat,lon,h);
            double dd[3];
            if(!m->displacement(lon,lat,mjd,dd,why,want_parts?&out.parts:nullptr))return false;
            double me=0,mn=0;
            grs80_metres_per_degree(lat,me,mn);
            out.llh[0]=lat-dd[1]/mn;
            out.llh[1]=lon-dd[0]/me;
            out.llh[2]=h-dd[2];
            for(int i=0;i<3;i++)out.enu[i]=dd[i];
            out.geodetic=true;
            break;
        }
        }
    }
    out.xyz[0]=x[0];
    out.xyz[1]=x[1];
    out.xyz[2]=x[2];
    return true;
}

bool DatumEngine::from_datum(const DatumDef &d,const DatumCoords &in,double mjd,double xyz[3],std::string *why,
                             double enu[3]) const
{
    const double year=datum_decimal_year(mjd);
    double x[3]={in.xyz[0],in.xyz[1],in.xyz[2]};
    size_t n=d.chain.size();
    //(a static datum's coordinates are its latitude, longitude and height:
    //its last step, the model, added back at them, as LINZ does)
    if(n>0&&d.chain[n-1].kind==DatumStepKind::Deformation)
    {
        const DeformationModel *m=model(d.chain[n-1].arg);
        if(!m)
        {
            if(why)*why="no deformation model";
            return false;
        }
        const double *llh=in.llh;
        double dd[3];
        if(!m->displacement(llh[1],llh[0],mjd,dd,why))return false;
        double me=0,mn=0;
        grs80_metres_per_degree(llh[0],me,mn);
        grs80_to_ecef(llh[0]+dd[1]/mn,llh[1]+dd[0]/me,llh[2]+dd[2],x);
        if(enu)for(int i=0;i<3;i++)enu[i]=dd[i];
        n--;
    }
    for(size_t i=n;i-->0;)
    {
        const DatumStep &s=d.chain[i];
        switch(s.kind)
        {
        case DatumStepKind::Helmert:
        case DatumStepKind::HelmertInverse:
        {
            const HelmertSet *h=helmert_set(s.arg);
            if(!h)
            {
                if(why)*why="no transformation "+s.arg;
                return false;
            }
            double o[3];
            helmert_apply(*h,(s.kind==DatumStepKind::Helmert)?-1.0:1.0,x,year,o);
            x[0]=o[0];
            x[1]=o[1];
            x[2]=o[2];
            break;
        }
        case DatumStepKind::Plate:
        {
            const PlatePole *p=pmm_plate(s.arg);
            if(!p)
            {
                if(why)*why="no plate "+s.arg+" in ITRF2020-PMM";
                return false;
            }
            double o[3];
            pmm_unfix(*p,x,year,d.epoch,o);
            x[0]=o[0];
            x[1]=o[1];
            x[2]=o[2];
            break;
        }
        case DatumStepKind::Deformation:
            if(why)*why=d.key+": a deformation model before the last step";
            return false;
        }
    }
    xyz[0]=x[0];
    xyz[1]=x[1];
    xyz[2]=x[2];
    return true;
}

bool DatumEngine::move(const DatumDef &d,const double xyz[3],double mjd_from,double mjd_to,double out[3],
                       std::string *why) const
{
    DatumCoords c;
    if(!to_datum(d,xyz,mjd_from,c,why))return false;
    return from_datum(d,c,mjd_to,out,why);
}

bool DatumEngine::undulation(const HeightDef &h,double lat,double lon,double &n,std::string *why) const
{
    const GeoidSurface *g=geoid(h.file);
    if(!g||!g->loaded())
    {
        if(why)*why="no "+h.name+" geoid loaded";
        return false;
    }
    if(!g->undulation(lat,lon,n))
    {
        if(why)*why="outside "+h.name+"'s geoid ("+g->name()+")";
        return false;
    }
    return true;
}

bool DatumEngine::height(const HeightDef &h,double lat,double lon,double ell_h,double &height,double &n,
                         std::string *why) const
{
    if(!undulation(h,lat,lon,n,why))return false;
    height=ell_h-n;
    return true;
}

}
