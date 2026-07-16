%%  TASK 1 : Pitch Axis Controller Design 
%%% GROUP WORK : NANDINI, SAMRA, SINEM, YEABA
clear; clc; close all;

%% 1) Physical Parameters (Table 1)
M        = 3.57;        % Mass of whole setup (kg)
l_boom   = 0.66;        % Length from pivot to heli body (m)
l_theta  = 0.014;       % Length of pendulum for pitch axis (m)
I_yy     = 0.93;        % Moment of inertia about y-axis (kg*m^2)
K_tau    = 4.25e-3;     % Coefficient of thrust (N/s)
g        = 9.81;        % Gravity (m/s^2)

M_q_nom  = 0.5;         % Nominal pitch damping
M_q_min  = 0.1;         % Minimum pitch damping
M_q_max  = 0.9;         % Maximum pitch damping

theta_rest = -25*pi/180; % Rest pitch angle (rad)

%% 2) Plant Construction
s = tf('s');

% Motor Dynamics
M_coll = 540/(s + 6);

% Linearised Pitch Plant 
Q_P = @(Mq) (K_tau*l_boom) / ...
    (I_yy*s^2 + Mq*s + M*g*l_theta*cos(theta_rest));

% Nominal plant
P_nom = M_coll * Q_P(M_q_nom);

%% 3) Controller Design (Classical PI + Lead)
K_gain_p = 250;         
C_PI_p   = (s + 0.5)/s; 
C_Lead_p = (s + 2)/(s + 20); 
C_pitch  = K_gain_p * C_PI_p * C_Lead_p;

%% 4) Loop Transfer Functions
L_pitch  = C_pitch * P_nom;           % Open Loop
T_pitch  = feedback(L_pitch, 1);       % Closed Loop
S_pitch  = feedback(1, L_pitch);       % Sensitivity
Tu_pitch = feedback(C_pitch, P_nom);   % Control effort

%% 5) Reference Pre-filter (Voltage Saturation Prevention)
tau_p = 1.0; 
F_pre = 1/(tau_p*s + 1);

%% ---------- REQUIRED FIGURES ----------
step_input_rad = 20*pi/180; % 20° command

% 1) Controller Bode
figure;
bode(C_pitch); grid on;
title('Pitch Controller Bode Plot');

% 2) Open-loop Bode (Nominal Plant)
figure;
margin(L_pitch); grid on;
title('Open-loop Pitch Bode Plot (Nominal)');

% 3) Closed-loop Step Response (20°)
figure;
[y_rad, t] = step(step_input_rad * F_pre * T_pitch, 15);
plot(t, y_rad*180/pi, 'LineWidth', 1.5); hold on;
yline(20, 'r--', 'Target (20°)');
grid on; xlabel('Time (s)'); ylabel('Pitch Angle (deg)');
title('Closed-loop Pitch Step Response (20°)');

% 4) Control Effort (Voltage Check)
figure;
[u, t_u] = step(step_input_rad * F_pre * Tu_pitch, 15);
plot(t_u, u, 'LineWidth', 1.5); hold on;
yline(5, 'r--', '+5V Limit'); yline(-5, 'r--', '-5V Limit');
grid on; xlabel('Time (s)'); ylabel('V_{coll} (V)');
title('Pitch Control Effort');

%% ---------- ERROR VERIFICATION ----------
[~, pm_nom] = margin(L_pitch);
S_j1 = abs(evalfr(S_pitch, 1j*1));
err_percent = 100 * S_j1;
max_v = max(abs(u));

stable_min = isstable(feedback(C_pitch * M_coll * Q_P(M_q_min), 1));
stable_max = isstable(feedback(C_pitch * M_coll * Q_P(M_q_max), 1));

fprintf('\n--- FINAL PITCH DESIGN VERIFICATION ---\n');
fprintf('Phase Margin (nominal): %.2f deg  (>= 20 deg)\n', pm_nom);
fprintf('Tracking Error @ 1 rad/s: %.2f %%  (< 10%%)\n', err_percent);
fprintf('Max Voltage Required: %.2f V  (< 5 V)\n', max_v);
fprintf('Stable for Mq_min (%.2f): %s\n', M_q_min, string(stable_min));
fprintf('Stable for Mq_max (%.2f): %s\n', M_q_max, string(stable_max));
