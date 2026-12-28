#ifndef GNSS_DROP_REPORT_H
#define GNSS_DROP_REPORT_H

//Samples dropped because the processing couldn't keep up with a live input,
//said in the log at once the first time, then added up and said at most
//every 5 s of the clock (someone reads the log as it comes). While it can't
//keep up there's a gap every chunk or two: a line for each, and a line for
//each satellite that lost lock in it, flooded jgnss's log on the mini PC (585
//lines in a minute).

#include <cstdio>
#include <set>
#include <string>
#include <vector>

namespace gnss {

class DropReport
{
public:
    double every_s=5;

    //a gap of ms, and the satellites that lost lock in it
    void add(double gap_ms,const std::vector<std::string> &lost_lock)
    {
        ms+=gap_ms;
        times++;
        lost.insert(lost_lock.begin(),lost_lock.end());
    }

    //the line to say at time now (s, any steady clock) if one's due, else
    //empty; all: whatever's left, whenever it was
    std::string due(double now,bool all=false)
    {
        if(times==0)return std::string();
        if(!all&&said_any&&(now-said_at<every_s))return std::string();
        char buf[160];
        if(times==1)snprintf(buf,sizeof(buf),"dropped %.0f ms of samples as the processing couldn't keep up",ms);
        else snprintf(buf,sizeof(buf),"dropped %.0f ms of samples in %d gaps as the processing couldn't keep up",ms,times);
        std::string s=buf;
        if(!lost.empty())
        {
            snprintf(buf,sizeof(buf),": %d satellite%s lost lock (",(int)lost.size(),(lost.size()==1)?"":"s");
            s+=buf;
            bool first=true;
            for(const std::string &x:lost)
            {
                s+=(first?"":" ")+x;
                first=false;
            }
            s+=")";
        }
        said_any=true;
        said_at=now;
        ms=0;
        times=0;
        lost.clear();
        return s;
    }

private:
    double ms=0;
    int times=0;
    std::set<std::string> lost;
    bool said_any=false;
    double said_at=0;
};

}

#endif
