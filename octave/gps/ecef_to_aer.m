function [azimuth,elev,slantRange] = ecef_to_aer(x,y,z,lat0,lon0,h0)
%ecef_to_aer azimuth, elevation (degrees) and slant range (m) of an ECEF
%point x,y,z (m) as seen from a WGS84 location latitude, longitude
%(degrees) and height (m). Replaces ecef2aer from the mapping toolbox.

[east,north,up]=ecef_to_enu(x,y,z,lat0,lon0,h0);
slantRange=sqrt(east.^2+north.^2+up.^2);
elev=asin(up./slantRange)*180/pi;
azimuth=mod(atan2(east,north)*180/pi,360);

end
