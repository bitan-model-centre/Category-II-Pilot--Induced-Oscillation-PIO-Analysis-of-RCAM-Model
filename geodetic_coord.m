function geo_vel = geodetic_coord(vel_b,eul,geo_pos)

%Euler Angles
phi= eul(1);
theta= eul(2);
psi= eul(3);

%Geodetic Positions
lat= geo_pos(1);
long= geo_pos(2);
h= geo_pos(3);

a= 6378137.0; %semi major axis
e= 0.081819190842622; %first eccentricity

cphi = cos(phi); sphi = sin(phi);
cth  = cos(theta); sth  = sin(theta);
cpsi = cos(psi); spsi = sin(psi);
dcm_bi = [cth*cpsi,                    cth*spsi,                   -sth;
    sphi*sth*cpsi - cphi*spsi,   sphi*sth*spsi + cphi*cpsi,   sphi*cth;
    cphi*sth*cpsi + sphi*spsi,   cphi*sth*spsi - sphi*cpsi,   cphi*cth]; 
%Velocity in NED Frame
vel_ned= dcm_bi.'*vel_b;

%Meridian Radius of Curvature
M= a*(1-e^2)/(1-e^2*sin(lat)^2);

%Prime Vertical Radius of Curvature
N= a/sqrt(1-e^2*sin(lat)^2);

%Geodetic Velocity
geo_vel= zeros(3,1);
geo_vel(1)= vel_ned(1)/(M+h);
geo_vel(2)= vel_ned(2)/((N+h)*cos(lat));
geo_vel(3)= -vel_ned(3);

end