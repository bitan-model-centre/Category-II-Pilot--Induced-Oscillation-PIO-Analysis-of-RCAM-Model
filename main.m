%% RCAM Comprehensive PIO Analysis Suite
clear; clc; close all;
reference_commands;
rcam_trim;

mdl = 'RCAM';
load_system(mdl);

% Blocking paths inside RCAM.slx
blk_rate_ail  = [mdl '/Actuators and Limiters/Rate Limiter'];
blk_delay_ail = [mdl '/Pilot Model and Full State Control/Aileron Command/transport_delay'];

% Saving nominal parameters so we can reset cleanly between studies
K_ar_nom = K_ar;
T_stop   = 30;

% Helper function for extracting steady-state metrics
extract_ss = @(out, idx_state, idx_u) local_extract(out, idx_state, idx_u);

% 1. LATERAL (AILERON) PIO BIFURCATION SWEEP (Nominal)
Kp_vals_lat = 0.0 : 0.4 : 4.8;
clear lat_nom;
reset_nominal(K_ar_nom, blk_rate_ail, blk_delay_ail);

for i = 1:length(Kp_vals_lat)
    Kp_lat = Kp_vals_lat(i);
    Kp_lon = 0; Kp_yaw = 1.5;
    A_p = deg2rad(5); A_q = 0; A_r = 0;
    Eng1_Fail = 0; Enable_Wind = 0; Wy_steady = 0;
    
    out = sim(mdl, 'StopTime', num2str(T_stop));
    tmp = extract_ss(out, 4, 1); % p (state 4), dA (u 1)
    tmp.Kp = Kp_lat;
    lat_nom(i) = tmp;
end
disp('--- 1. Lateral (Aileron) Nominal ---');
disp(struct2table(rmfield(lat_nom, {'t','x_full','u_full'})));

% 2. LONGITUDINAL (ELEVATOR) PIO BIFURCATION SWEEP
Kp_vals_lon = 0.0 : 0.4 : 4.8;
clear lon_nom;
reset_nominal(K_ar_nom, blk_rate_ail, blk_delay_ail);

for i = 1:length(Kp_vals_lon)
    Kp_lat = 0;
    Kp_lon = Kp_vals_lon(i); Kp_yaw = 1.5;
    A_p = 0; A_q = deg2rad(5); A_r = 0;
    Eng1_Fail = 0; Enable_Wind = 0; Wy_steady = 0;
    
    out = sim(mdl, 'StopTime', num2str(T_stop));
    tmp = extract_ss(out, 5, 2); % q (state 5), dE (u 2)
    tmp.Kp = Kp_lon;
    lon_nom(i) = tmp;
end
disp('--- 2. Longitudinal (Elevator) Nominal ---');
disp(struct2table(rmfield(lon_nom, {'t','x_full','u_full'})));

% 3. AILERON-RUDDER COUPLING (K_ar = 0 vs Nominal)
K_ar = 0; % Disable turn coordination
clear lat_no_kar;
for i = 1:length(Kp_vals_lat)
    Kp_lat = Kp_vals_lat(i);
    Kp_lon = 0; A_p = deg2rad(5); A_q = 0;
    out = sim(mdl, 'StopTime', num2str(T_stop));
    tmp = extract_ss(out, 4, 1);
    tmp.Kp = Kp_lat;
    lat_no_kar(i) = tmp;
end
K_ar = K_ar_nom; % Restore

% 4. ACTUATOR RATE LIMIT SENSITIVITY (at Kp_lat = 2.0)
rate_limits = [15, 25, Inf]; % deg/s
Kp_lat = 2.0; Kp_lon = 0; A_p = deg2rad(5); A_q = 0;
clear res_rate;

for i = 1:length(rate_limits)
    rl = rate_limits(i);
    if isinf(rl)
        set_param(blk_rate_ail, 'RisingSlewLimit', 'inf', 'FallingSlewLimit', '-inf');
    else
        set_param(blk_rate_ail, 'RisingSlewLimit', sprintf('deg2rad(%g)', rl), ...
                                'FallingSlewLimit', sprintf('-deg2rad(%g)', rl));
    end
    out = sim(mdl, 'StopTime', num2str(T_stop));
    tmp = extract_ss(out, 4, 1);
    tmp.RateLimit_dps = rl;
    res_rate(i) = tmp;
end
reset_nominal(K_ar_nom, blk_rate_ail, blk_delay_ail);

% 5. PILOT TRANSPORT DELAY SENSITIVITY (0.15s, 0.25s, 0.35s at Kp_lat = 2.0)
delays = [0.15, 0.25, 0.35];
clear res_del;

for i = 1:length(delays)
    set_param(blk_delay_ail, 'Value', num2str(delays(i)));
    out = sim(mdl, 'StopTime', num2str(T_stop));
    tmp = extract_ss(out, 4, 1);
    tmp.Delay_s = delays(i);
    res_del(i) = tmp;
end
reset_nominal(K_ar_nom, blk_rate_ail, blk_delay_ail);

% 6. DOUBLET AMPLITUDE TRIGGER TEST (Subcritical Hopf Check at Kp_lat = 1.6)
amps_dps = [2, 5, 10];
Kp_lat = 1.6; Kp_lon = 0; A_q = 0;
clear res_amp;

for i = 1:length(amps_dps)
    A_p = deg2rad(amps_dps(i));
    out = sim(mdl, 'StopTime', num2str(T_stop));
    tmp = extract_ss(out, 4, 1);
    tmp.Amp_dps = amps_dps(i);
    res_amp(i) = tmp;
end

% 7. OPERATIONAL DISTURBANCES (Engine Failure & Dryden Wind at Kp_lat = 2.0)
Kp_lat = 2.0; Kp_lon = 0; A_p = 0; A_q = 0;

% 7a. Single-Engine Failure
Eng1_Fail = 1; t_fail_on = 5; t_fail_off = 30;
Enable_Wind = 0; Wy_steady = 0;
out_eng = sim(mdl, 'StopTime', num2str(T_stop));
res_eng = extract_ss(out_eng, 4, 1);

% 7b. Dryden Turbulence + Crosswind
Eng1_Fail = 0; t_fail_on = 0; t_fail_off = 0;
Enable_Wind = 1; Wy_steady = 5; % 5 m/s crosswind
out_wind = sim(mdl, 'StopTime', num2str(T_stop));
res_wind = extract_ss(out_wind, 4, 1);

% Restore clean baseline in workspace
Enable_Wind = 0; Wy_steady = 0; Eng1_Fail = 0;
reset_nominal(K_ar_nom, blk_rate_ail, blk_delay_ail);

% SUMMARY FIGURES
% Fig 1: Lateral vs Longitudinal Bifurcation + K_ar Effect
figure('Color','w','Position',[100 100 900 420]);
subplot(1,2,1); hold on; grid on;
plot([lat_nom.Kp],    [lat_nom.pk2pk],    '-o', 'LineWidth', 1.5, 'DisplayName', 'Nominal K_{ar}');
plot([lat_no_kar.Kp], [lat_no_kar.pk2pk], '--s', 'LineWidth', 1.5, 'DisplayName', 'K_{ar} = 0 (No Coord.)');
xline(Kp_lin_roll, ':k', 'K_{p,lin,roll}', 'LabelVerticalAlignment', 'bottom');
xlabel('Pilot Roll Gain K_{p,lat}'); ylabel('Steady-State p_{pk-pk} [deg/s]');
title('Lateral PIO Bifurcation'); legend('Location','northwest');

subplot(1,2,2); hold on; grid on;
plot([lon_nom.Kp], [lon_nom.pk2pk], '-o', 'Color', [0.85 0.33 0.1], 'LineWidth', 1.5);
xline(Kp_lin_pitch, ':k', 'K_{p,lin,pitch}', 'LabelVerticalAlignment', 'bottom');
xlabel('Pilot Pitch Gain K_{p,lon}'); ylabel('Steady-State q_{pk-pk} [deg/s]');
title('Longitudinal PIO Bifurcation');

% Fig 2: Rate Limit, Delay, and Amplitude Sensitivity
figure('Color','w','Position',[120 120 1100 350]);
subplot(1,3,1); hold on; grid on;
for i = 1:length(res_rate)
    plot(res_rate(i).t, res_rate(i).x_full, 'LineWidth', 1.2, ...
        'DisplayName', sprintf('%g deg/s', res_rate(i).RateLimit_dps));
end
xlabel('Time [s]'); ylabel('p [deg/s]'); title('Rate Limit Sensitivity'); legend;

subplot(1,3,2); hold on; grid on;
for i = 1:length(res_del)
    plot(res_del(i).t, res_del(i).x_full, 'LineWidth', 1.2, ...
        'DisplayName', sprintf('\\tau_p = %.2f s', res_del(i).Delay_s));
end
xlabel('Time [s]'); ylabel('p [deg/s]'); title('Pilot Delay Sensitivity'); legend;

subplot(1,3,3); hold on; grid on;
for i = 1:length(res_amp)
    plot(res_amp(i).t, res_amp(i).x_full, 'LineWidth', 1.2, ...
        'DisplayName', sprintf('A_p = %g deg/s', res_amp(i).Amp_dps));
end
xlabel('Time [s]'); ylabel('p [deg/s]'); title('Amplitude Trigger (K_{p,lat}=1.6)'); legend;

% Fig 3: Operational Disturbance Triggers (Engine Failure & Wind)
figure('Color','w','Position',[140 140 850 380]);
subplot(2,1,1); grid on;
plot(res_eng.t, res_eng.x_full, 'r', 'LineWidth', 1.3);
ylabel('p [deg/s]'); title('Single-Engine Failure (t = 5 s, K_{p,lat} = 2.0)');

subplot(2,1,2); grid on;
plot(res_wind.t, res_wind.x_full, 'b', 'LineWidth', 1.3);
xlabel('Time [s]'); ylabel('p [deg/s]');
title('Dryden Turbulence + 5 m/s Crosswind (K_{p,lat} = 2.0)');

% Local Helper Functions
function reset_nominal(K_ar_nom, blk_rate, blk_delay)
    assignin('base', 'K_ar', K_ar_nom);
    set_param(blk_rate,  'RisingSlewLimit', 'deg2rad(25)', 'FallingSlewLimit', '-deg2rad(25)');
    set_param(blk_delay, 'Value', '0.25');
end

function s = local_extract(out, idx_state, idx_u)
    st_sig = out.logsout.get('states').Values;
    u_sig  = out.logsout.get('u_act').Values;
    t = st_sig.Time(:);
    X = squeeze(st_sig.Data);
    U = squeeze(u_sig.Data);
    if size(X,1) ~= length(t) && size(X,2) == length(t), X = X.'; end
    if size(U,1) ~= length(t) && size(U,2) == length(t), U = U.'; end
    
    idx_ss = (t >= 20);
    x_ss = rad2deg(X(idx_ss, idx_state));
    u_ss = rad2deg(U(idx_ss, idx_u));
    
    s.pk2pk   = max(x_ss) - min(x_ss);
    s.u_pk2pk = max(u_ss) - min(u_ss);
    s.t       = t;
    s.x_full  = rad2deg(X(:, idx_state));
    s.u_full  = rad2deg(U(:, idx_u));
end

idx_lat_pio = find([lat_nom.pk2pk] > 1.0, 1);
idx_lon_pio = find([lon_nom.pk2pk] > 1.0, 1);
fprintf('Nonlinear PIO Onset: Kp_lat ≈ %.2f (Linear: %.2f) | Kp_lon ≈ %.2f (Linear: %.2f)\n', ...
    lat_nom(idx_lat_pio).Kp, Kp_lin_roll, lon_nom(idx_lon_pio).Kp, Kp_lin_pitch);