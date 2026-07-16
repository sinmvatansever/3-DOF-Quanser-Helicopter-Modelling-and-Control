
%% TASK 2  GROUP WORK : NANDINI, SAMRA, SINEM, YEABA
%% Travel: Classical controller
%% Pitch : DOFB (LQR + LQE) with saturation + sensor noise

clear; clc; close all;

%% ---------------------------------------------------------
%% 0) Laplace variable
%% ---------------------------------------------------------
s = tf('s');

%% ---------------------------------------------------------
%% 1) PHYSICAL PARAMETERS ( TABLES)
%% ---------------------------------------------------------
m        = 1.15;          % kg  mass of rotor assembly
M        = 3.57;          % kg  mass of whole setup
l_boom   = 0.66;          % m   pivot to heli body
l_phi    = 0.004;         % m   roll pendulum length
l_theta  = 0.014;         % m   pitch pendulum length
l_h      = 0.177;         % m   pivot to rotor
I_xx     = 0.036;         % kg*m^2 inertia about x-axis
I_yy     = 0.93;          % kg*m^2 inertia about y-axis
I_zz     = 0.93;          % kg*m^2 inertia about z-axis
K_tau    = 4.25e-3;       % N/s thrust coefficient
g        = 9.81;          % m/s^2 gravity
theta_rest = deg2rad(-25);
L_p      = 0.11;          % roll damping
M_q      = 0.5;           % pitch damping

% Motor dynamics
M_cyc  = 780/(s + 6);     % cyclic motor (roll)
M_coll = 540/(s + 6);     % collective motor (pitch)


%% PART A) TRAVEL AXIS – CLASSICAL CONTROL


%% A1) Trim & travel damping
w_bar = (M*g*l_theta*abs(sin(theta_rest))) / (K_tau*l_boom);
K_v   = 0.0125*w_bar*K_tau*l_boom;

%% A2) Inner roll loop (from Task 1)
P_roll = M_cyc*(K_tau*l_h)/(I_xx*s^2 + L_p*s + m*g*l_phi);
C_roll = 75*((s+0.8)/s)*((s+3)/(s+25));
T_roll = minreal(feedback(C_roll*P_roll,1),1e-6);

%% A3) Augmented travel plant
G_psi_phi = (K_tau*w_bar*l_boom)/(I_zz*s^2 + K_v*s);
G_travel  = minreal(T_roll*G_psi_phi,1e-6);

%% A4) Travel controller (PID + filtered D)
Kp_tr=0.25; Ki_tr=0.015; Kd_tr=2.0; tau_tr=0.15;
C_travel = Kp_tr + Ki_tr/s + (Kd_tr*s)/(tau_tr*s+1);

%% A5) Required travel plots
figure; bode(C_travel); grid on;
title('Travel Controller Bode Plot');

L_tr = minreal(C_travel*G_travel,1e-6);
figure; margin(L_tr); grid on;
title('Travel Open-loop Bode (Controller + Plant)');

T_tr = feedback(L_tr,1);
Kref_tr = 1/dcgain(T_tr);

figure;
[y_tr,t_tr] = step(Kref_tr*deg2rad(20)*T_tr,120);
plot(t_tr,rad2deg(y_tr),'LineWidth',1.6); hold on;
yline(20,'r--','Target');
grid on; xlabel('Time (s)'); ylabel('Travel Angle (deg)');
title('Travel Axis Closed-loop Step Response (20°)');


%% PART B) PITCH AXIS – DOFB (LQR + LQE)


%% B1) Pitch plant with motor dynamics (state-space)
a_motor = 6;  b_motor = 540;

k_theta = (M*g*l_theta*cos(theta_rest))/I_yy;
d_theta = M_q/I_yy;
k_w     = (K_tau*l_boom)/I_yy;

A = [-a_motor, 0, 0;
      0, 0, 1;
      k_w, -k_theta, -d_theta];
B = [b_motor;0;0];
C = [0 1 0];
D = 0;

P_pitch = ss(A,B,C,D);

%% B2) LQR regulator
Q = diag([1e-4,300,10]);
R = 1;
K_lqr = lqr(A,B,Q,R);

%% B3) LQE (Kalman estimator)
Vd = diag([1e-3,1e-4,1e-3]);
Vn = 1e-3;
L_kf = lqe(A,eye(3),C,Vd,Vn);

%% B4) Reference gain for tracking
Acl = A-B*K_lqr;
Nbar = -1/(C*(Acl\B));

%% B5) DOFB controller realization
Ac = A-B*K_lqr-L_kf*C;
Bc = [B*Nbar L_kf];
Cc = -K_lqr;
Dc = [Nbar 0];

Gc_dofb = ss(Ac,Bc,Cc,Dc);

%% B6) Required pitch Bode plots
Gc_yu = ss(Ac,Bc(:,2),Cc,Dc(2));
figure; bode(Gc_yu); grid on;
title('Pitch DOFB Controller Bode (y → u)');

L_pitch = series(Gc_yu,P_pitch);
figure; margin(L_pitch); grid on;
title('Pitch DOFB Open-loop Bode (Controller + Plant)');


%% B7) Nonlinear simulation (saturation + sensor noise)
%%
rng(1);
Vmax = 5;
r = deg2rad(15);
dt=1e-3; t=0:dt:10;

sigma_theta = deg2rad(0.17);   % noise

x=zeros(3,length(t));
xhat=x; y=zeros(1,length(t)); u=y;

results=struct();

for ksim=1:2
    noisy = (ksim==2);
    x(:)=0; xhat(:)=0; u(:)=0;

    for k=1:length(t)-1
        noise = noisy*sigma_theta*randn();
        y(k)=C*x(:,k)+noise;

        u_uns = -K_lqr*xhat(:,k)+Nbar*r;
        u(k)=max(min(u_uns,Vmax),-Vmax);

        x(:,k+1)=x(:,k)+dt*(A*x(:,k)+B*u(k));
        xhat(:,k+1)=xhat(:,k)+dt*(A*xhat(:,k)+B*u(k)+L_kf*(y(k)-C*xhat(:,k)));
    end
    y(end)=C*x(:,end);
    results(ksim).theta=y;
    results(ksim).u=u;
end

%% Pitch response (noise + noiseless)
figure;
plot(t,rad2deg(results(2).theta),'LineWidth',0.8); hold on;
plot(t,rad2deg(results(1).theta),'LineWidth',2.2);
yline(15,'r--','Target');
grid on; xlabel('Time (s)'); ylabel('Pitch Angle (deg)');
title('Pitch DOFB Step Response (15°) with/without Sensor Noise');
legend('With sensor noise','Noiseless','Target','Location','best');

%% Control effort
figure;
plot(t,results(2).u,'LineWidth',1); hold on;
plot(t,results(1).u,'LineWidth',2);
yline(5,'r--'); yline(-5,'r--');
grid on; xlabel('Time (s)'); ylabel('u (V)');
title('Pitch DOFB Control Effort with Saturation');
legend('With noise','Noiseless','±5 V','Location','best');

%% 
%% FINAL VERIFICATION
%%
[~,pm_pitch]=margin(L_pitch);
fprintf('\n--- FINAL VERIFICATION ---\n');

fprintf('Max voltage used: %.2f V\n',max(abs(results(2).u)));
