function [x,y,z] = lla_to_ecef(lat,lon,h)
%lla_to_ecef WGS84 geodetic latitude, longitude (degrees) and height (m)
%to ECEF x,y,z (m)

a=6378137;
f=1/298.257223563;
e2=f*(2-f);

lat=lat*pi/180;
lon=lon*pi/180;
N=a./sqrt(1-e2*sin(lat).^2);
x=(N+h).*cos(lat).*cos(lon);
y=(N+h).*cos(lat).*sin(lon);
z=(N*(1-e2)+h).*sin(lat);

end
