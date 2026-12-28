#ifndef GNSS_GPS_TIME_H
#define GNSS_GPS_TIME_H

#include <string>

namespace gnss {

//GPS calendar date/time to continuous GPS week and seconds of week.
//port of gps_time_from_calendar.m
void gps_time_from_calendar(int year,int month,int day,int hour,int minute,double second,int &week,double &sow);

//GPS week + seconds of week back to a calendar date
void calendar_from_gps_time(int week,double sow,int &year,int &month,int &day,int &hour,int &minute,double &second);

//'ddd HH:MM:SS' from a GPS time of week. port of gps_tow_to_str.m
std::string gps_tow_to_str(double tow);

}

#endif
