#include "nmea.h"
#include "geoid.h"
#include "gps_time.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <tuple>

namespace gnss {

std::string nmea_finish(const std::string &body)
{
    unsigned char cs=0;
    for(char c:body)cs^=(unsigned char)c;
    char buf[8];
    snprintf(buf,sizeof(buf),"*%02X\r\n",cs);
    return "$"+body+buf;
}

static void utc(int gps_week,double gps_tow,int leap_seconds,int &Y,int &M,int &D,int &h,int &m,double &s,bool leap_second=false)
{
    //(in a leap second: the second after 23:59:59, written 23:59:60)
    if(leap_second)
    {
        calendar_from_gps_time(gps_week,gps_tow-leap_seconds-1,Y,M,D,h,m,s);
        s+=1;
        return;
    }
    calendar_from_gps_time(gps_week,gps_tow-leap_seconds,Y,M,D,h,m,s);
}

static std::string latlon(double lat,double lon)
{
    char buf[64];
    double alat=std::abs(lat),alon=std::abs(lon);
    int dlat=(int)alat,dlon=(int)alon;
    snprintf(buf,sizeof(buf),"%02d%010.7f,%c,%03d%010.7f,%c",dlat,(alat-dlat)*60,(lat>=0)?'N':'S',dlon,(alon-dlon)*60,(lon>=0)?'E':'W');
    return buf;
}

std::string nmea_gga(int gps_week,double gps_tow,int leap_seconds,double lat,double lon,double height,int nsats,double hdop,int quality,double age,int station,bool leap_second,const char *talker)
{
    int Y,M,D,h,m;
    double s;
    utc(gps_week,gps_tow,leap_seconds,Y,M,D,h,m,s,leap_second);
    char buf[160];
    //the altitude is above mean sea level (the EGM96 geoid), and the geoid
    //separation is the geoid's height above the WGS84 ellipsoid: their sum is
    //the ellipsoidal height
    const double N=geoid_height_egm96(lat,lon);
    char diff[32]=",";
    if(std::isfinite(age))snprintf(diff,sizeof(diff),"%.1f,%04d",age,std::max(0,station));
    //(RTK's, quality 2, 4 or 5: the altitude to the mm, less the geoid
    //separation as it's written, so their sum is the height to the mm. Over
    //NMEA's 82 characters, as other RTK receivers' are)
    if((quality==2)||(quality==4)||(quality==5))
    {
        const double Nw=std::round(N*10)/10;
        snprintf(buf,sizeof(buf),"%.2sGGA,%02d%02d%05.2f,%s,%d,%02d,%.1f,%.3f,M,%.1f,M,%s",talker,h,m,s,latlon(lat,lon).c_str(),quality,nsats,hdop,height-Nw,Nw,diff);
    }
    else snprintf(buf,sizeof(buf),"%.2sGGA,%02d%02d%05.2f,%s,%d,%02d,%.1f,%.1f,M,%.1f,M,%s",talker,h,m,s,latlon(lat,lon).c_str(),quality,nsats,hdop,height-N,N,diff);
    return nmea_finish(buf);
}

std::string nmea_rmc(int gps_week,double gps_tow,int leap_seconds,double lat,double lon,double speed_knots,double course_deg,char mode,bool leap_second,const char *talker,bool nav_status)
{
    int Y,M,D,h,m;
    double s;
    utc(gps_week,gps_tow,leap_seconds,Y,M,D,h,m,s,leap_second);
    char speed[32],course[32];
    snprintf(speed,sizeof(speed),"%.1f",std::isfinite(speed_knots)?speed_knots:0.0);
    if(std::isfinite(course_deg))snprintf(course,sizeof(course),"%.1f",course_deg);
    else course[0]=0;
    char buf[160];
    snprintf(buf,sizeof(buf),"%.2sRMC,%02d%02d%05.2f,A,%s,%s,%s,%02d%02d%02d,,,%c%s",talker,h,m,s,latlon(lat,lon).c_str(),speed,course,D,M,Y%100,mode,nav_status?",V":"");
    return nmea_finish(buf);
}

bool nmea_sat_number(const SatId &sat,int &system_id,int &id,const char *&talker)
{
    if(sat.qzss())
    {
        system_id=5;
        id=sat.prn-192;
        talker="GQ";
        return true;
    }
    if((sat.system==System::GPS)&&(sat.prn>=1)&&(sat.prn<=32))
    {
        system_id=1;
        id=sat.prn;
        talker="GP";
        return true;
    }
    if((sat.system==System::Galileo)&&(sat.prn>=1)&&(sat.prn<=36))
    {
        system_id=3;
        id=sat.prn;
        talker="GA";
        return true;
    }
    if((sat.system==System::BeiDou)&&(sat.prn>=1)&&(sat.prn<=63))
    {
        system_id=4;
        id=sat.prn;
        talker="GB";
        return true;
    }
    return false;
}

bool nmea_sbas_number(int prn,int &id)
{
    if((prn<120)||(prn>151))return false;
    id=prn-87;
    return true;
}

void nmea_error_ellipse(double var_e,double var_n,double cov_en,double &major,double &minor,double &orientation)
{
    //(the eigenvalues of [[var_e, cov_en], [cov_en, var_n]]; the major axis
    //at half of atan2(2 cov, var_e-var_n) from east, anticlockwise)
    const double mid=(var_e+var_n)/2,half=(var_e-var_n)/2;
    const double r=std::sqrt(half*half+cov_en*cov_en);
    major=std::sqrt(std::max(0.0,mid+r));
    minor=std::sqrt(std::max(0.0,mid-r));
    double a=(r>0)?90-0.5*std::atan2(2*cov_en,var_e-var_n)*180/PI:0;
    a=std::fmod(a,180.0);
    if(a<0)a+=180;
    orientation=a;
}

std::string nmea_gst(int gps_week,double gps_tow,int leap_seconds,double rms,const double sigma_enu[3],double cov_en,bool leap_second,const char *talker)
{
    int Y,M,D,h,m;
    double s;
    utc(gps_week,gps_tow,leap_seconds,Y,M,D,h,m,s,leap_second);
    double major,minor,orient;
    nmea_error_ellipse(sigma_enu[0]*sigma_enu[0],sigma_enu[1]*sigma_enu[1],std::isfinite(cov_en)?cov_en:0.0,major,minor,orient);
    char r[32]="";
    if(std::isfinite(rms))snprintf(r,sizeof(r),"%.3f",rms);
    char buf[200];
    snprintf(buf,sizeof(buf),"%.2sGST,%02d%02d%05.2f,%s,%.3f,%.3f,%.1f,%.3f,%.3f,%.3f",talker,h,m,s,r,major,minor,orient,sigma_enu[1],sigma_enu[0],sigma_enu[2]);
    return nmea_finish(buf);
}

std::string nmea_gsa(const std::vector<int> &ids,double pdop,double hdop,double vdop,int system_id,int fix_type,const char *talker)
{
    char buf[64];
    snprintf(buf,sizeof(buf),"%.2sGSA,A,%d",talker,fix_type);
    std::string b=buf;
    for(size_t i=0;i<12;i++)
    {
        b+=',';
        if((i<ids.size())&&(ids[i]>0))
        {
            snprintf(buf,sizeof(buf),"%02d",ids[i]);
            b+=buf;
        }
    }
    for(double v:{pdop,hdop,vdop})
    {
        b+=',';
        if(std::isfinite(v))
        {
            snprintf(buf,sizeof(buf),"%.2f",v);
            b+=buf;
        }
    }
    if(system_id>0)
    {
        snprintf(buf,sizeof(buf),",%X",system_id);
        b+=buf;
    }
    return nmea_finish(b);
}

std::string nmea_gsv(const char *talker,int signal_id,const std::vector<NmeaSkySat> &all)
{
    //(NMEA's message counts are one digit: 9 sentences of 4 at most)
    const size_t n=std::min<size_t>(all.size(),36);
    if(!n)return std::string();
    const size_t msgs=(n+3)/4;
    std::string out;
    char buf[64];
    for(size_t k=0;k<msgs;k++)
    {
        snprintf(buf,sizeof(buf),"%.2sGSV,%d,%d,%02d",talker,(int)msgs,(int)(k+1),(int)n);
        std::string b=buf;
        for(size_t i=4*k;i<std::min(n,4*k+4);i++)
        {
            const NmeaSkySat &s=all[i];
            snprintf(buf,sizeof(buf),",%02d,",s.id);
            b+=buf;
            if(std::isfinite(s.el))
            {
                snprintf(buf,sizeof(buf),"%02d",(int)std::lround(std::min(90.0,std::max(0.0,s.el))));
                b+=buf;
            }
            b+=',';
            if(std::isfinite(s.az))
            {
                int a=(int)std::lround(s.az)%360;
                if(a<0)a+=360;
                snprintf(buf,sizeof(buf),"%03d",a);
                b+=buf;
            }
            b+=',';
            if(std::isfinite(s.cn0))
            {
                snprintf(buf,sizeof(buf),"%02d",(int)std::lround(std::min(99.0,std::max(0.0,s.cn0))));
                b+=buf;
            }
        }
        if(signal_id>=0)
        {
            snprintf(buf,sizeof(buf),",%X",signal_id&15);
            b+=buf;
        }
        out+=nmea_finish(b);
    }
    return out;
}

std::string nmea_vtg(double course_deg,double speed_ms,char mode,const char *talker)
{
    char course[32]="";
    if(std::isfinite(course_deg))snprintf(course,sizeof(course),"%.2f",course_deg);
    const double v=std::isfinite(speed_ms)?speed_ms:0.0;
    char buf[160];
    snprintf(buf,sizeof(buf),"%.2sVTG,%s,T,,M,%.3f,N,%.3f,K,%c",talker,course,v*3600/1852,v*3.6,mode);
    return nmea_finish(buf);
}

std::string nmea_sentences(const NmeaFix &f)
{
    std::string out=nmea_gga(f.gps_week,f.gps_tow,f.leap_seconds,f.lat,f.lon,f.height,f.nsats,f.hdop,f.quality,f.age,f.station,f.leap_second,"GN");
    //(RMC's mode: D with SBAS's corrections (GGA's 2), as the --nmea file's
    //A there, which QGIS takes to override GGA's differential)
    const char mode=((f.quality==2)&&(f.mode=='A'))?'D':f.mode;
    out+=nmea_rmc(f.gps_week,f.gps_tow,f.leap_seconds,f.lat,f.lon,std::isfinite(f.speed_ms)?f.speed_ms*3600/1852:NAN,f.course_deg,mode,f.leap_second,"GN",true);
    if(f.sky)
    {
        //GSA: a system's satellites in the position (12 a sentence), the
        //systems in their IDs' order
        const double pdop=(std::isfinite(f.hdop)&&std::isfinite(f.vdop))?std::sqrt(f.hdop*f.hdop+f.vdop*f.vdop):NAN;
        std::map<int,std::vector<int>> used;
        for(const SatId &x:f.used)
        {
            int sys,id;
            const char *t;
            if(nmea_sat_number(x,sys,id,t))used[sys].push_back(id);
        }
        for(auto &kv:used)
        {
            std::vector<int> &v=kv.second;
            std::sort(v.begin(),v.end());
            v.erase(std::unique(v.begin(),v.end()),v.end());
            for(size_t i=0;i<v.size();i+=12)
                out+=nmea_gsa(std::vector<int>(v.begin()+(long)i,v.begin()+(long)std::min(v.size(),i+12)),pdop,f.hdop,f.vdop,kv.first);
        }
        //GSV: each system's satellites in view (its talker's) on each
        //signal, each satellite once, in their IDs' order
        std::map<std::tuple<int,std::string,int>,std::map<int,NmeaSkySat>> groups;
        for(const NmeaFix::Sat &x:f.in_view)
        {
            //(in view: above the horizon, where it is known)
            if(!std::isfinite(x.el)||!std::isfinite(x.az)||(x.el<0))continue;
            int sys=1,id=0;
            const char *t="GP";
            if(x.sbas_prn?!nmea_sbas_number(x.sbas_prn,id):!nmea_sat_number(x.sat,sys,id,t))continue;
            NmeaSkySat s;
            s.id=id;
            s.el=x.el;
            s.az=x.az;
            s.cn0=x.cn0;
            groups[std::make_tuple(sys,std::string(t),x.signal_id)].insert({id,s});
        }
        for(const auto &g:groups)
        {
            std::vector<NmeaSkySat> v;
            for(const auto &kv:g.second)v.push_back(kv.second);
            out+=nmea_gsv(std::get<1>(g.first).c_str(),std::get<2>(g.first),v);
        }
    }
    if(std::isfinite(f.sigma_enu[0])&&std::isfinite(f.sigma_enu[1])&&std::isfinite(f.sigma_enu[2]))
        out+=nmea_gst(f.gps_week,f.gps_tow,f.leap_seconds,f.rms,f.sigma_enu,f.cov_en,f.leap_second,"GN");
    //(VTG's mode: A, else D, RTK's too)
    out+=nmea_vtg(f.course_deg,f.speed_ms,(mode=='A')?'A':'D',"GN");
    return out;
}

}
