#include "gps_time.h"
#include "octave_compat.h"

#include <cmath>
#include <cstdio>

namespace gnss {

//days since 1970-01-01 (Howard Hinnant's algorithm)
static long long days_from_civil(long long y,unsigned m,unsigned d)
{
    y-=m<=2;
    const long long era=(y>=0?y:y-399)/400;
    const unsigned yoe=(unsigned)(y-era*400);
    const unsigned doy=(153*(m+(m>2?-3:9))+2)/5+d-1;
    const unsigned doe=yoe*365+yoe/4-yoe/100+doy;
    return era*146097+(long long)doe-719468;
}

static void civil_from_days(long long z,int &y,int &m,int &d)
{
    z+=719468;
    const long long era=(z>=0?z:z-146096)/146097;
    const unsigned doe=(unsigned)(z-era*146097);
    const unsigned yoe=(doe-doe/1460+doe/36524-doe/146096)/365;
    const long long yy=(long long)yoe+era*400;
    const unsigned doy=doe-(365*yoe+yoe/4-yoe/100);
    const unsigned mp=(5*doy+2)/153;
    d=(int)(doy-(153*mp+2)/5+1);
    m=(int)(mp<10?mp+3:mp-9);
    y=(int)(yy+(m<=2));
}

void gps_time_from_calendar(int year,int month,int day,int hour,int minute,double second,int &week,double &sow)
{
    long long days=days_from_civil(year,month,day)-days_from_civil(1980,1,6);//GPS epoch 6 Jan 1980
    //(a date whose week no int holds, a garbled file's year: the week is
    //held at 2^24 either way (320,000 years off) rather than cast out of
    //range (undefined), and sow carries the rest, so the time is still far
    //off, never chosen, and a week difference can't overflow an int)
    const double far=16777216.0;
    const double w=std::floor(days/7.0);
    week=(w>far)?(int)far:((w<-far)?-(int)far:(int)w);
    sow=(days-7*(long long)week)*86400.0+hour*3600.0+minute*60.0+second;
}

void calendar_from_gps_time(int week,double sow,int &year,int &month,int &day,int &hour,int &minute,double &second)
{
    long long days=(long long)std::floor(sow/86400.0);
    double s=sow-days*86400.0;
    civil_from_days(days_from_civil(1980,1,6)+7LL*week+days,year,month,day);
    hour=(int)std::floor(s/3600);
    s-=hour*3600;
    minute=(int)std::floor(s/60);
    second=s-minute*60;
}

std::string gps_tow_to_str(double tow)
{
    static const char *days[7]={"Sun","Mon","Tue","Wed","Thu","Fri","Sat"};
    tow=octave_mod(tow,604800);
    int day=(int)std::floor(tow/86400);
    double s=tow-day*86400;
    int h=(int)std::floor(s/3600);
    s-=h*3600;
    int mi=(int)std::floor(s/60);
    int sec=(int)std::floor(s-mi*60);
    char buf[32];
    snprintf(buf,sizeof(buf),"%s %02d:%02d:%02d",days[day],h,mi,sec);
    return buf;
}

}
