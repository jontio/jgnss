function str = gps_tow_to_str(tow)
%gps_tow_to_str formats a GPS time of week in seconds as 'ddd HH:MM:SS'
%   e.g. gps_tow_to_str(81120) returns 'Sun 22:32:00'. The GPS week starts at
%   midnight Saturday/Sunday. Replaces datestr(datetime(...)) which Octave
%   doesn't have.

days={'Sun','Mon','Tue','Wed','Thu','Fri','Sat'};
tow=mod(tow,604800);
day=floor(tow/86400);
s=tow-day*86400;
h=floor(s/3600);
s=s-h*3600;
mi=floor(s/60);
s=floor(s-mi*60);
str=sprintf('%s %02d:%02d:%02d',days{day+1},h,mi,s);

end
