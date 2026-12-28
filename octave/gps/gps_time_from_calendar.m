function [week,sow] = gps_time_from_calendar(year,month,day,hour,minute,second)
%gps_time_from_calendar converts a GPS calendar date/time into a continuous
%GPS week number (not mod 1024) and seconds of week.
%   [week,sow] = gps_time_from_calendar(2020,10,25,22,32,0) gives week 2129
%   and sow 81120. hour, minute and second default to 0.

if(nargin<4)hour=0;end
if(nargin<5)minute=0;end
if(nargin<6)second=0;end

days=datenum(year,month,day)-datenum(1980,1,6);%GPS epoch 6 Jan 1980
week=floor(days/7);
sow=(days-7*week)*86400+hour*3600+minute*60+second;

end
