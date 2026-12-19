function y = air_calc(x,w_e)

y= zeros(8,1); 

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

cphi = cos(phi); sphi = sin(phi);
cth  = cos(theta); sth  = sin(theta);
cpsi = cos(psi); spsi = sin(psi);
dcm_bi = [cth*cpsi,                    cth*spsi,                   -sth;
    sphi*sth*cpsi - cphi*spsi,   sphi*sth*spsi + cphi*cpsi,   sphi*cth;
    cphi*sth*cpsi + sphi*spsi,   cphi*sth*spsi - sphi*cpsi,   cphi*cth]; 

%w_e
WXE= w_e(1); %longitudinal wind
WYE= w_e(2); %lateral wind
WZE= w_e(3); %vertical wind
W_b= dcm_bi*w_e;
ua= u- W_b(1);
va= v- W_b(2);
wa= w- W_b(3);

vel_ned= dcm_bi.'*[u; v; w]; %velocity in body frame

y(1)= -pd; %h
y(2)= vel_ned(1);
y(3)= vel_ned(2);
y(4)= vel_ned(3);
y(5)= norm([ua; va; wa]); %wind velocity
y(6)= atan2(wa,ua); %angle of attack
y(7)= asin((va)/y(5)); %angle of sideslip
y(8)= atan2(-y(4), sqrt(y(2)^2+y(3)^2)); %climb angle

end

