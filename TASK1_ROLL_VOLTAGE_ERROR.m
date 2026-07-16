%% TASK 1 : Roll Axis Controller Design 
%GROUP WORK : NANDINI, SAMRA, SINEM, YEABA
clear; clc; close all;

% 1. Physical Parameters (Table 1)
m        = 1.15;        % mass of rotor assembly (kg)
l_h      = 0.177;       % length from pivot to rotor (m)
l_phi    = 0.004;       % length of pendulum for roll axis (m)
I_xx     = 0.036;       % moment of inertia about x-axis (Nm)
K_tau    = 4.25e-3;     % coefficient of thrust (N/s)
g        = 9.81;        % gravity (m/s^2)
L_p_nom  = 0.11;        % nominal roll damping
L_p_min  = 0.02;        % minimum roll damping
L_p_max  = 0.20;        % maximum roll damping

% 2. Plant and Motor Dynamics
s = tf('s');
M_cyc = 780/(s + 6);    % Motor Dynamics
% Plant Function Q_R(s) derived from linearized Equation 1
Q_R   = @(Lp) (K_tau*l_h)/(I_xx*s^2 + Lp*s + m*g*l_phi);

P_nom = M_cyc * Q_R(L_p_nom); % Nominal Open Loop Plant

% 3. Controller Design
K_gain = 75;
C_PI   = (s + 0.8)/s;
C_Lead = (s + 3)/(s + 25);
C_roll = K_gain * C_PI * C_Lead;

% 4. Closed Loop Transfer Functions
L_nom  = C_roll * P_nom;            % Open Loop (Controller * Plant)
T_nom  = feedback(L_nom, 1);        % Complementary Sensitivity (Ref to Out)
S_nom  = feedback(1, L_nom);        % Sensitivity (Ref to Error)
Tu_nom = feedback(C_roll, P_nom);   % Ref to Control Effort (Voltage)

% 5. Reference Pre-filter (FIXES SATURATION)
% This filter sits outside the loop; it doesn't change PM or tracking error.
tau   = 0.25;            % Time constant
F_pre = 1 / (tau*s + 1); 

%% ---- FIGURES ----
% Controller Bode
figure; bode(C_roll); grid on;
title('Controller Bode Plot');

% Open-loop Bode (Nominal) - Verification of Phase Margin
figure; margin(L_nom); grid on;
title('Open-loop Bode Plot (Nominal)');

% Closed-loop Step Response (20°)
figure;
step_input = 20*pi/180; % Target 20 degrees converted to radians
[y, t] = step(step_input * F_pre * T_nom, 10); % Apply pre-filter
plot(t, y*180/pi, 'LineWidth', 1.5); hold on;
yline(20, 'r--', 'Target (20°)');
grid on; xlabel('Time (s)'); ylabel('Roll Angle (deg)');
title('Closed-loop Step Response (20°)');

% Control Effort (Voltage Check)
figure;
[u, t_u] = step(step_input * F_pre * Tu_nom, 10); % Apply pre-filter
plot(t_u, u, 'LineWidth', 1.5, 'Color', [0.4660 0.6740 0.1880]); hold on;
yline(5, 'r--', 'Limit (+5V)'); yline(-5, 'r--', 'Limit (-5V)');
grid on; xlabel('Time (s)'); ylabel('Voltage (V)');
title('Control Effort (V_{cyc}) - Saturation Check');

%% ---- VERIFICATION ----
[~, pm_nom] = margin(L_nom);
S_j1 = abs(evalfr(S_nom, 1i*1));
error_1rad = 100 * S_j1;
max_v = max(abs(u));
stable_min = isstable(feedback(C_roll*M_cyc*Q_R(L_p_min), 1));
stable_max = isstable(feedback(C_roll*M_cyc*Q_R(L_p_max), 1));

fprintf('\n--- Final Design Verification ---\n');
fprintf('Phase Margin (nominal): %.2f deg (Criteria: >20)\n', pm_nom);
fprintf('Tracking Error @ 1 rad/s: %.2f %% (Criteria: <10)\n', error_1rad);
fprintf('Max Voltage Required: %.2f V (Criteria: <5)\n', max_v);
fprintf('Stable for Lp_min (%.2f): %s\n', L_p_min, string(stable_min));
fprintf('Stable for Lp_max (%.2f): %s\n', L_p_max, string(stable_max));


