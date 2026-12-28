function dIon1 = klobuchar(fi,lambda,elev,azimuth,tow,alfa,beta)
%klobuchar ionospheric delay for GPS L1 using the broadcast Klobuchar model
%   dIon1 = klobuchar(fi,lambda,elev,azimuth,tow,alfa,beta)
%   fi        receiver latitude (degrees)
%   lambda    receiver longitude (degrees)
%   elev      satellite elevation (degrees)
%   azimuth   satellite azimuth (degrees)
%   tow       GPS time of week (s)
%   alfa,beta the 4 ion alpha and beta values from the nav file
%   dIon1     L1 ionospheric delay in meters (subtract from the pseudorange)
%
%   Same interface as Meysam Mahooti's klobuchar used in the writeup.
%   Written from IS-GPS-200 20.3.3.5.2.5 (figure 20-4).

c=2.99792458e8;

%everything in semicircles as per the spec
phi_u=fi/180;
lambda_u=lambda/180;
E=elev/180;
A=azimuth*pi/180;

%earth centred angle
psi=0.0137/(E+0.11)-0.022;

%latitude of the ionospheric pierce point
phi_i=phi_u+psi*cos(A);
phi_i=min(max(phi_i,-0.416),0.416);

%longitude of the ionospheric pierce point
lambda_i=lambda_u+psi*sin(A)/cos(phi_i*pi);

%geomagnetic latitude of the pierce point
phi_m=phi_i+0.064*cos((lambda_i-1.617)*pi);

%local time at the pierce point
t=4.32e4*lambda_i+tow;
t=mod(t,86400);

%obliquity factor
F=1+16*(0.53-E)^3;

%period and amplitude of the cosine
PER=sum(beta(:)'.*(phi_m.^(0:3)));
if(PER<72000)
    PER=72000;
end
AMP=sum(alfa(:)'.*(phi_m.^(0:3)));
if(AMP<0)
    AMP=0;
end

x=2*pi*(t-50400)/PER;
if(abs(x)<1.57)
    T_iono=F*(5e-9+AMP*(1-x^2/2+x^4/24));
else
    T_iono=F*5e-9;
end

dIon1=c*T_iono;

end
