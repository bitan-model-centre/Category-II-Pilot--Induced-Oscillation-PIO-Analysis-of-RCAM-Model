function xdot = rcam(x,U, rho, g)

%initialize output vector
xdot= zeros(12,1);

%x
u= x(1); %x-velocity in body frame
v= x(2); %y-velocity in body frame
w= x(3); %z-velocity in body frame
p= x(4); %roll rate
q= x(5); %pitch rate
r= x(6); %yaw rate
phi= x(7); %euler angle about x-axis
theta= x(8); %euler angle about y-axis
psi= x(9); %euler angle about z-axis
pn= x(10); %x- coordinate in NED frame
pe= x(11); %y- coordinate in NED frame
pd= x(12); %z- coordinate in NED frame

%u
DA= U(1); %aileron deflection
DE= U(2); %elevator deflection
DR= U(3); %rudder deflection
TH1= U(4); %throttle 1 deflection
TH2= U(5); %throttle 2 deflection
WXE= U(6); %longitudinal wind
WYE= U(7); %lateral wind
WZE= U(8); %vertical wind

m= 120000; %mass of aircraft
I= m* [40.07 0 2.098;
    0 64 0;
    2.098 0 99.92]; %moment of inertia about centre of gravity

L= 6.6; %generalized length
LT= 24.8; %distance b/w CG and AC of tail
S= 260; %wing plan-form area
ST= 64; %tail plan-form area
b= 44.8; %wingspan
c= 6.6; %mean aerodynamic chord
%coordinates for application point of thrust
XAPT1= 0;
YAPT1= 7.94;
ZAPT1= 1.9;
XAPT2= 0;
YAPT2= -7.94;
ZAPT2= 1.9;

cphi = cos(phi); sphi = sin(phi);
cth  = cos(theta); sth  = sin(theta);
cpsi = cos(psi); spsi = sin(psi);
dcm_bi = [cth*cpsi,                    cth*spsi,                   -sth;
    sphi*sth*cpsi - cphi*spsi,   sphi*sth*spsi + cphi*cpsi,   sphi*cth;
    cphi*sth*cpsi + sphi*spsi,   cphi*sth*spsi - sphi*cpsi,   cphi*cth];

W_b= dcm_bi*[WXE; WYE; WZE];
ua= u- W_b(1);
va= v- W_b(2);
wa= w- W_b(3);
V= norm([ua; va; wa]); %wind velocity
alpha= atan2(wa,ua); %angle of attack
beta= asin(va/V); %angle of sideslip
alpha_o= 11.5*pi/180; %AoA at lift=0
epsilon= 0.25*(alpha-alpha_o); %down-wash angle

CLWB= 5.5*(alpha- alpha_o); %CL for wing/body alone
CLT= (ST/S)*3.1*(alpha- epsilon+ DE+ 1.3*q*LT/V); %CL for tail
CL=  CLWB+ CLT; %Coefficient of Lift
CD= 0.13+ 0.07*(CLWB -0.45)^2; %Coefficient of Drag
CY= -1.6*beta+ 0.24*DR; %Coefficient of Side Force
Q= 0.5* rho* V^2; %Dynamic Pressure
Fw= [-CD; CY; -CL]* Q*S; %Aerodynamic forces in wind frame

ca = cos(alpha); sa = sin(alpha);
cb = cos(beta);  sb = sin(beta);
dcm_bw = [ca*cb, -ca*sb, -sa;
    sb,     cb,     0;
    sa*cb, -sa*sb,  ca];
Fb= dcm_bw.'*Fw; %Aerodynamic forces in body frame
%Throttle forces
Fth1= TH1*m*g;
Fth2= TH2*m*g;
Feng= [Fth1+Fth2; 0; 0];
Fg= dcm_bi*[0; 0; m*g]; %Gravitational Force
F= Fb+ Feng+ Fg; %Total Force
 
C_moments= [-1.4*beta;
    -0.59-3.1*(ST*LT/(S*L))*(alpha- alpha_o);
    (1-alpha*180/(15*pi))*beta] + ...
    [-11 0 5;
        0 -4.03*(ST*LT/L)^2 /S 0;
        1.7 0 -11.5]*(L/V)* [p; q; r] + ...
    [-0.6 0 0.22;
        0 -3.1*(ST*LT/(S*L)) 0;
        0 0 -0.63]* [DA; DE; DR];
CR= C_moments(1); %Coefficient of Rolling Moment
CM= C_moments(2); %Coefficient of Pitching Moment
CN= C_moments(3); %Coefficient of Yawing Moment
Mb= [CR*b; CM*c; CN*b]*Q*S; %Moment about CG
Meng= cross([XAPT1 YAPT1 ZAPT1]',[Fth1; 0; 0])+ cross([XAPT2 YAPT2 ZAPT2]',[Fth2; 0; 0]); %Moment due to throttles
M= Mb+ Meng; %Total Moment

H= [1 sin(phi)*tan(theta) cos(phi)*tan(theta);
    0 cos(phi) -sin(phi);
    0 sin(phi)/cos(theta) cos(phi)/cos(theta)];

%Flat Earth Equations of Motion
xdot(1:3)= F/m - cross(x(4:6),x(1:3)); %Force Balance Equation
xdot(4:6)= I\ (M - cross(x(4:6),I*x(4:6))); %Moment Balance Equation
xdot(7:9)= H* x(4:6); %Euler Kinematic Equation
xdot(10:12)= dcm_bi.'* x(1:3); %Navigation Equation

end