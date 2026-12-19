reference_commands;
% Trimming for steady, level flight

[g0, gamma_o_ellip, R_lat0] = gravity(h_cmd, lat0); %g
rho0 = density(h_cmd, gamma_o_ellip, R_lat0, lat0, long0); %rho

H = diag(ones(1, 14)); %penalty matrix
% Decision vector
build_Q = @(Z) [ ...
    subsref(rcam([Z(1:9); 0; 0; -h_cmd], [Z(10:14); 0; 0; 0], rho0, g0), substruct('()', {1:9})); ... %xdot=0
    sqrt(Z(1)^2 + Z(2)^2 + Z(3)^2) - V_cmd; ... %Va= V_cmd= 80
    Z(8) - atan2(Z(3), Z(1)); ... %gamma=0
    Z(2); Z(7); Z(9) ... % v=phi=psi=0
    ];

Z_star = [V_cmd; zeros(13, 1)]; % initial guess
opts = optimset('TolX', 1e-12, 'TolFun', 1e-12, 'MaxFunEvals', 20000, 'MaxIter', 15000);
for k = 1:4
    [Z_star, fval] = fminsearch(@(Z) build_Q(Z)' * H * build_Q(Z), Z_star, opts); %taking cost function
end

x_trim = [Z_star(1:9); 0; 0; -h_cmd];
u_trim = Z_star(10:14);
dE0    = u_trim(2);
dTH0   = 0.5 * (u_trim(4) + u_trim(5));
fprintf('Trim Cost = %.2e | dE0 = %.3f deg | dTH0 = %.4f\n', fval, rad2deg(dE0), dTH0);

% Linearize & Compute Stabilization + Linear PIO Limits
nx = 12; nu = 5; eps_val = 1e-6;
A = zeros(nx, nx); B = zeros(nx, nu);
W_zero = [0; 0; 0];

%Numerical partial derivatives
for i = 1:nx
    dx = zeros(nx, 1); dx(i) = eps_val;
    A(:, i) = (rcam(x_trim + dx, [u_trim; W_zero], rho0, g0) - ...
        rcam(x_trim - dx, [u_trim; W_zero], rho0, g0)) / (2 * eps_val);
end
for j = 1:nu
    du = zeros(8, 1); du(j) = eps_val;
    B(:, j) = (rcam(x_trim, [u_trim; W_zero] + du, rho0, g0) - ...
        rcam(x_trim, [u_trim; W_zero] - du, rho0, g0)) / (2 * eps_val);
end

% Outputs: [x(1:9); h; Va; beta; pe]
alpha0 = atan2(x_trim(3), x_trim(1));
V0     = norm(x_trim(1:3));
C = zeros(13, nx);
C(1:9, 1:9) = eye(9);
C(10, 12) = -1;
C(11, 1)  = cos(alpha0); C(11, 3) = sin(alpha0);
C(12, 2)  = 1 / V0;
C(13, 11) = 1;
sys_ol = ss(A, B, C, zeros(13, nu));

% Background autopilot stabilization gains
K_theta = -1.20;
K_h = 0.32 / V0;
G_V = (tf(sys_ol(11, 4)) + tf(sys_ol(11, 5))) * tf(1, [1.5 1]);
C_V  = pidtune(G_V, 'PI', 0.25);
K_V  = C_V.Kp;
K_iV  = C_V.Ki;

K_ar  = -B(6, 1) / B(6, 3);
K_beta = 0.85;
K_phi = -1.10;
K_psi = (0.22 * V0) / g0;
K_y = 0.07 / V0;

Kp_lat= 0;
Kp_lon= 0;
Kp_yaw= 1.5;

% Building closed-loop A_cl (autopilot closed, pilot gain Kp_lat = 0)
K_fb = zeros(5, 12);
K_fb(1, 7)  = -K_phi;
K_fb(1, 9)  = -K_phi * K_psi;
K_fb(1, 11) = -K_phi * K_y;
K_fb(2, 8)  = -K_theta;
K_fb(2, 12) =  K_theta * K_h;
K_fb(3, 2)  = -K_beta / V0;
K_fb(3, 6)  =  Kp_yaw;
K_fb(3, :)  =  K_fb(3, :) + K_ar * K_fb(1, :);
A_cl = A + B * K_fb;

% Augmenting with actuator lag (0.15s) and 3rd-order Pade pilot delay (0.25s)
tau_p = 0.25;
A_d = [-12/tau_p, -60/tau_p^2, -120/tau_p^3; 1, 0, 0; 0, 1, 0];
B_d = [1; 0; 0];
C_d = [24/tau_p, 0, 240/tau_p^3];
D_d = -1;
tau_a = 0.15;
B_roll_eff = B(:, 1) + K_ar * B(:, 3);

% Finding exact closed-loop Hopf bifurcation gain (max real eigenvalue = 0)
kp_test = linspace(0.05, 15.0, 3000);
Kp_lin_roll = NaN;
c_p = [0 0 0 1 zeros(1, 8)];

for idx = 1:length(kp_test)
    kp = kp_test(idx);
    A_aug = [A_cl,              B_roll_eff, zeros(12, 3);
        kp * D_d * c_p,   -1/tau_a,    C_d / tau_a;
        B_d * kp * c_p,    zeros(3,1), A_d];
    ev = eig(A_aug);
    if any(real(ev) >= 0 & abs(imag(ev)) > 0.1)
        Kp_lin_roll = kp;
        break;
    end
end
if isnan(Kp_lin_roll)
    error('No oscillatory instability found in kp_test range [%.2f, %.2f]. Increase upper bound.', kp_test(1), kp_test(end));
end

[nd, dd] = pade(0.25, 3); G_del = tf(nd, dd);
[Kp_lin_pitch, ~] = margin(-tf(sys_ol(5, 2)) * tf(1, [0.15 1]) * G_del);
fprintf('Linear PIO Limits: Kp_lin_roll = %.3f | Kp_lin_pitch = %.3f\n', Kp_lin_roll, Kp_lin_pitch);