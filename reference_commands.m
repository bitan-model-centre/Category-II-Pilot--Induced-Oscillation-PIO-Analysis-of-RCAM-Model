%Commanded Airspeed
V_cmd= 80;
t_V= 0;
dV_step= 0;

%Commanded Altitude
h_cmd= 1000;
h_dot_cmd= 0;
t_h= 0;

%Commanded Flight Path Angle
t1=0;
t2=0;
gamma_step1= 0;
gamma_step2= 0;

%Commanded Heading
psi_slope= 0;
t_turn= 0;

y_cmd= 0; %Commanded Lateral Position
phi_cmd= 0; %Commanded Bank Angle
beta_cmd= 0; %Commanded Sideslip

%Commanded angular velocity doublets
t_doublet= [1.0 2.0 3.0];
A_p= 0;
A_q= 0;
A_r= 0;

%Wind Turbulence Bus (Dryden Turbulence Filter)
Enable_Wind= 0;
Wx_steady= 0;
Wy_steady= 0;
Wz_shear= 0;
W20= 15.4;
sigma_x= 0.1* W20;
if(h_cmd< 305)
    sigma_y= sigma_x;
    sigma_z= (0.177+0.0027*h_cmd)^0.4* sigma_x;
    Lx= h_cmd/(0.177+0.0027*h_cmd)^1.2;
    Ly= Lx;
    Lz= h_cmd;
else
    sigma_y= sigma_x;
    sigma_z= sigma_x;
    Lx= 305;
    Ly= 305;
    Lz= 305;
end

%Fault and Delay Injection
Eng1_Fail= 0;
t_fail_on= 0;
t_fail_off= 0;

%initial latitude and longitude
lat0= deg2rad(22.57);
long0= deg2rad(88.36);

