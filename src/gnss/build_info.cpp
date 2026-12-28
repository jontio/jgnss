#include "build_info.h"

#include <cstdio>

namespace gnss {

std::string build_summary()
{
    //(in UTC, "built 2026-12-08 19:30:10 UTC, git abc1234": the GUI shows
    //the receiver's log and gnss_ppp's console as they are, and every time
    //it shows is UTC (the user, 9 Dec 2026: "UTC is the standard"; "any
    //local time should be in brackets"). Until then the local time of the
    //machine it ran on, "2026-12-09 08:30:10 NZDT")
    int y=0,mo=0,d=0,h=0,mi=0,s=0;
    if(std::sscanf(build_time_utc,"%d-%d-%dT%d:%d:%d",&y,&mo,&d,&h,&mi,&s)!=6)
        return std::string("built ")+build_time_utc+", git "+build_git;
    char buf[64];
    std::snprintf(buf,sizeof(buf),"%04d-%02d-%02d %02d:%02d:%02d UTC",y,mo,d,h,mi,s);
    return std::string("built ")+buf+", git "+build_git;
}

}
