function [east,north,up] = ecef_to_enu(x,y,z,lat0,lon0,h0)
%ecef_to_enu ECEF point(s) x,y,z (m) to east, north, up (m) relative to a
%reference location given as WGS84 latitude, longitude (degrees) and height
%(m). Replaces ecef2ned from the mapping toolbox (up = -down).

[x0,y0,z0]=lla_to_ecef(lat0,lon0,h0);
dx=x-x0;
dy=y-y0;
dz=z-z0;

lat0=lat0*pi/180;
lon0=lon0*pi/180;
east=-sin(lon0)*dx+cos(lon0)*dy;
north=-sin(lat0)*cos(lon0)*dx-sin(lat0)*sin(lon0)*dy+cos(lat0)*dz;
up=cos(lat0)*cos(lon0)*dx+cos(lat0)*sin(lon0)*dy+sin(lat0)*dz;

end
