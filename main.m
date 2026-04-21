%% CLEAR WORKSPACE
clear; close all; clc;

%% LOAD PARAMETERS
parameters;

%% RUN PARAMETER IDENTIFICATION
% Skipped, since the Parameters are identified

%% RUN ONM SIMULATION
ONM_NOM_OUT = sim("model_nonlinear.slx");

%% RUN PADE APPROXIMATION
% Default Pade Approximation calculation is included in the parameters 
% file.
% Now overwrite the default one using the current data from ONM Simulation

Pade.tau_ips.time    = ONM_NOM_OUT.Nom_tau_ips;
Pade.tau_seg_2.time  = ONM_NOM_OUT.Nom_tau_seg_2; 

% The ABCD Matrix are for the tau_ips ss approximation
[Pade.num,Pade.den] = padecoef(Pade.tau_ips.time,4);
[Pade.tau_ips.A, ...
    Pade.tau_ips.B, ...
    Pade.tau_ips.C, ...
    Pade.tau_ips.D] = tf2ss(Pade.num,Pade.den);

% The ABCD Matrix are for the tau_seg_2 ss approximation
[Pade.num,Pade.den] = padecoef(Pade.tau_seg_2.time,4);
[Pade.tau_seg_2.A, ...
    Pade.tau_seg_2.B, ...
    Pade.tau_seg_2.C, ...
    Pade.tau_seg_2.D] = tf2ss(Pade.num,Pade.den);

%% UPDATE THE NOMINAL OPERATING CONDITION FOR NNM
% This step overwrites the normalization point in the NNM
% Nonlinear Normalized Model using the fresh obtained values from ONM
% steady state simulation
Nom.omega_e = ONM_NOM_OUT.Nom_omega_e;
Nom.p_m     = ONM_NOM_OUT.Nom_p_m;
Nom.theta_m = ONM_NOM_OUT.Nom_theta_m;

%% UPDATE THE INITIAL CONDITION FOR ONM
% This is so to better compare the NNM and ONM model response close to the
% initial of the simulation.
par.omega_einit = Nom.omega_e;
par.pinit       = Nom.p_m;
par.thetainit   = Nom.theta_m;


%% RUN LINMOD ON NNM
[Lin.A, Lin.B, Lin.C, Lin.D, Lin.x] = linmod("model_normalized", Lin.op.states, Lin.op.u);


%% LOAD REAL MEASUREMENT DATA
% Note: measurement data files (studentId_*.mat) are not included in this
% repository. Provide your own .mat file with the same structure.
ValidationData = load("your_measurement_data.mat");


%% RUN MODEL COMPARE
LIN_ON_COMPARE_OUT = sim("model_compare_linear_nonlinear.slx", ValidationData.meas.time);


%% PLOT MODEL COMPARISON
PLOT.time        = LIN_ON_COMPARE_OUT.tout;
PLOT.ONM.omega_e = LIN_ON_COMPARE_OUT.ONM_omega_e;
PLOT.SSM.omega_e = LIN_ON_COMPARE_OUT.SSM_omega_e;
PLOT.REA.omega_e = LIN_ON_COMPARE_OUT.REAL_omega_e;
PLOT.ONM.p_m     = LIN_ON_COMPARE_OUT.ONM_p_m;

figure;
hold on;
plot(PLOT.time, ValidationData.meas.u_alpha.signals.values * 40, "Color", "yellow", "LineWidth", 0.1);
plot(PLOT.time, PLOT.ONM.omega_e, "Color", "blue",  "LineWidth", 1.5);
plot(PLOT.time, PLOT.SSM.omega_e, "Color", "green", "LineWidth", 1.5);
plot(PLOT.time, PLOT.REA.omega_e, "Color", "red",   "LineWidth", 1.5);
xlabel('Time (s)');
ylabel('Angular Velocity (rad/s)');
legend("u_{alpha} x 40", 'ONM', 'SSM', 'Real Data');
title('Comparison of Model Outputs');
grid on;


%% NEW SYSTEM MATRICES WITH PLANT EXTENSION

Exten.A = [Lin.A  Lin.B*Exten.C_e;
           zeros(width(Exten.A_e), length(Lin.A)) Exten.A_e];

Exten.B = [Lin.B*Exten.D_e;
           Exten.B_e];

Exten.C = [Lin.C Lin.D*Exten.C_e];

Exten.D = [Lin.D*Exten.D_e];


%% FEEDBACK GAIN
CTR.K = lqr(Exten.A, Exten.B, Exten.C'*Exten.C, CTR.R);


%% OBSERVER
% The observer gain q is tuned so that the largest pole of (A-LC) is
% approximately 3x larger in magnitude than the largest pole of (A-BK).
% All observer poles must have negative real parts to guarantee stability.
CTR.q = 0.000001;
CTR.L = lqr(Exten.A', Exten.C', Exten.B * Exten.B', CTR.q)';

sys_observer = ss(Exten.A - CTR.L*Exten.C, Exten.B, Exten.C, [0 0]);
sys_sys      = ss(Exten.A - Exten.B*CTR.K, Exten.B, Exten.C, Exten.D);

POLE.OBS = pole(sys_observer);
POLE.SYS = pole(sys_sys);


%% NORMALIZATION MATRICES
ISCS.T_u     = [Nom.u_alpha 0; 0 Nom.delta_u_zeta];
ISCS.T_u_inv = inv(ISCS.T_u);
ISCS.T_y     = Nom.omega_e;
ISCS.T_y_inv = inv(ISCS.T_y);


%% RUN OBSERVER COMPARISON
LIN_ON_OBS_OUT = sim("model_compare_observer.slx", ValidationData.meas.time);

%% PLOT OBSERVER OUTPUT
PLOT.time            = LIN_ON_OBS_OUT.tout;
PLOT.OBS.omega_e_in  = LIN_ON_OBS_OUT.OBS_omega_e_in;
PLOT.OBS.omega_e     = LIN_ON_OBS_OUT.OBS_omega_e;
PLOT.ONM.omega_e     = LIN_ON_OBS_OUT.ONM_omega_e;
PLOT.SSM.omega_e     = LIN_ON_OBS_OUT.SSM_omega_e;
PLOT.REA.omega_e     = LIN_ON_OBS_OUT.REAL_omega_e;
PLOT.ONM.p_m         = LIN_ON_OBS_OUT.ONM_p_m;

figure;
hold on;
plot(PLOT.time, PLOT.OBS.omega_e_in, "Color", "yellow", "LineWidth", 1);
plot(PLOT.time, PLOT.OBS.omega_e, "LineWidth", 1);
xlabel('Time (s)');
ylabel('Angular Velocity (rad/s)');
legend("\omega_e Input", "\omega_e Observer");
title("Observer vs. Nonlinear Model");
grid on;


%% CONTROLLER MATRICES
D_c = zeros(2,1);

ISCS.A = [Exten.A_e  -Exten.B_e*CTR.K;
          zeros(width(Exten.A), length(Exten.A_e))  Exten.A - Exten.B*CTR.K - CTR.L*Exten.C];

ISCS.B = [Exten.B_e*D_c;
          -CTR.L];

ISCS.C = [Exten.C_e  -Exten.D_e*CTR.K];

ISCS.D = [Exten.D_e*D_c];

sys_controller = ss(ISCS.A, ISCS.B, ISCS.C, ISCS.D);


%% COST FUNCTION
COST.k_zeta = 2.3345e-4;
COST.k_max  = 1 / (1 - COST.k_zeta * (Nom.delta_u_zeta^2));


%% DISCRETIZE THE CONTROLLER
sys_ctr_d = c2d(sys_controller, 0.001, "tustin");

ISCS.Ad = sys_ctr_d.A;
ISCS.Bd = sys_ctr_d.B;
ISCS.Cd = sys_ctr_d.C;
ISCS.Dd = sys_ctr_d.D;


%% SIMULATE CONTROLLER
CTR_ENV_OUT = sim("model_controller_env.slx");

figure;
PLOT.CTR.time         = CTR_ENV_OUT.tout;
PLOT.CTR.omega_e      = CTR_ENV_OUT.CTR_omega_e;
PLOT.CTR.cost         = CTR_ENV_OUT.CTR_COST;
PLOT.CTR.u_alpha      = CTR_ENV_OUT.CTR_u_alpha;
PLOT.CTR.delta_u_zeta = CTR_ENV_OUT.CTR_delta_u_zeta;

subplot(2,1,1);
hold on;
plot(PLOT.CTR.time, PLOT.CTR.omega_e, "LineWidth", 1.5);
plot(PLOT.CTR.time, PLOT.CTR.cost);
xlabel('Time (s)');
ylabel('Angular Velocity (rad/s)');
title('Controller Simulation — Engine Speed & Cost');
legend("\omega_e", "Cost");
grid on;

subplot(2,1,2);
hold on;
plot(PLOT.CTR.time, PLOT.CTR.u_alpha * 10, "LineWidth", 1.5);
plot(PLOT.CTR.time, PLOT.CTR.delta_u_zeta);
xlabel('Time (s)');
ylabel('Control Input');
title('Control Inputs');
legend("u_{\alpha} x 10", "\Delta u_{\zeta}");
grid on;

fprintf("Final Cost: %f\n", CTR_ENV_OUT.CTR_COST_fin);
