function [lat,lon,h] = ecef_to_lla(x,y,z)
%ecef_to_lla ECEF x,y,z (m) to WGS84 geodetic latitude, longitude
%(degrees) and height (m). Replaces ecef2lla from the mapping toolbox.

a=6378137;
f=1/298.257223563;
e2=f*(2-f);

lon=atan2(y,x);
p=sqrt(x.^2+y.^2);
lat=atan2(z,p*(1-e2));
for k=1:10
    N=a./sqrt(1-e2*sin(lat).^2);
    h=p./cos(lat)-N;
    lat=atan2(z,p.*(1-e2*N./(N+h)));
end
N=a./sqrt(1-e2*sin(lat).^2);
h=p./cos(lat)-N;

lat=lat*180/pi;
lon=lon*180/pi;

end
