function rho = density(h,gamma_o,R_lat,lat,long)

%N= geoidheight(lat, long); Geoid Undulation from EGM96 (unsupported in SIMULINK)
N = -54.6; % Geoid undulation near (22.57N, 88.36E)
z= h- N; %Geometric Altitude MSL
g_o= 9.80665; %standard gravity
H= (gamma_o/g_o)* (R_lat*z/(R_lat+z));
R= 287.05; %gas constant

if(H<11000) %Troposphere
    rho_b= 1.22500; %Base Density
    T_b= 288.15; %Base Temperature
    L_b= -0.0065; %Lapse Rate
    H_b= 0; %Base Altitude
    rho= rho_b*(T_b/(T_b+ L_b*(H-H_b)))^(g_o/(R*L_b)+1);
else %computed up to around 20000m (Lower Stratosphere)
    rho_b= 0.363918; %Base Density
    T_b= 216.65; %Base Temperature
    L_b= 0; %Lapse Rate
    H_b= 11000; %Base Altitude
    rho= rho_b*exp(-0.034163195* (H-H_b)/T_b);
end

end