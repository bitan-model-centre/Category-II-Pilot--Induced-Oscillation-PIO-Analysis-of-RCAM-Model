function [g,gamma_o,R_lat] = gravity(h,lat)

%WGS84 Ellipsoidal Gravity

%Normal gravity on the ellipsoid surface
gamma_o= 9.7803253359* ((1+ 0.00193185265241* sin(lat)^2)/ sqrt(1- 0.00669437999014* sin(lat)^2));

a= 6378137.0; %equatorial radius
f= 1/298.257223563; %flattening
m= 0.0034497865; %centrifugal ratio
R_lat= 1+f+m-2*f*sin(lat)^2;

%Gravity at geodetic altitude
g= gamma_o* (1- (2/a)*R_lat*h +3*h^2/a^2);

end