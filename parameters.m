% Version 2025-11-17
% Parameters Identified

% DEFINE INITIAL PARAMETERS FOR PARAMETER IDENTIFICATION AND LINEARIZATION

% Defining engine and environmental parameters:
par.cp          = 1003;             % [J/(kg*K)] Specific heat capacity at constant pressure.
par.cv          = 717;              % [J/(kg*K)] Specific heat capacity at constant volume.
par.kappa       = par.cp/par.cv;    % [-]        Heat capacity ratio or adiabatic index
par.epsilon     = 10;               % [-]        Compression Ratio
par.p_e         = 1e5;              % [Pa]       Pressure of the exhaust gas remaining in the cylinder. 97497
par.R           = 287;              % [J/(kg*K)] Universal gas constant of air.
par.theta_a     = 295;              % [K]        Temperature upstream (ambient).
par.theta_in    = 307;
par.p_a         = 1e5;              % [Pa]       Pressure upstream (ambient).
par.Vd          = 2.48e-3;          % [m^3]      Displacement volume of the engine
par.Vc          = 2.48e-4;          % [m^3]      Compression volume of the engine
par.omega_e     = 125;              % [rad/s]    Engine speed
par.sigma_0     = 14.7;             % [-]

par.H_l         = 42.5e+6;          % [J/kg]     Lower heating value
par.k_zeta      = 2.3345e-4;        % [1/(°CA)^2]

par.eta_gen     = 0.7;              % [-]        Generator Efficiency

par.lambdalw    = 1.03799;
%par.Vm          = 0.007131796875; %
%par.Vm          = 0.007697812500000; % studentId_0026.mat %%%%%
%par.Vm          = 0.008168136108398; % studentId_0027.mat
par.Vm          = 0.006343399017334; % dynamic_0003.mat
%par.Vm          = 0.007131796875000; % dynamic_0002.mat
%par.Vm          = 0.007427097839355; % studentId_0026 & studentId_0026.mat

%%  DEFINE NOMINAL OPERATING POINT

% Top level nominal conditions
par.nom.u_alpha_notused = 1.5;
par.nom.du_ign_notused = 0;
par.nom.omega_e_notused = 183.3;

% Intake Manifold nominal conditions (for the 2 states norm)
par.nom.theta = 295;
par.nom.p_m = 7144;

% Engine Inertial nominal conditions

        
%% These are the results of the parameter identification. It is used in the linearization file.

% Throttle Area (Identified 2025-10-30)
%par.alpha_0 = 1.285206002806707e-06;        % 3e-6 [m^2]          
%par.alpha_1 = 5.873008927496097e-06;        % 6e-6 [m^2]

% Throttle Area (Identified 2025-11-04) Using dynamic Data
%par.alpha_0 = 1.787525179997128e-06;
%par.alpha_1 = 5.709592161286874e-06;

% Throttle Area (Identified 2025-11-10) Using dynamic Data studentId_0026
par.alpha_0 = 1.972470627075360e-06;
par.alpha_1 = 5.603999155987928e-06;


% Throttle Air Mass Flow


% Intake Manifold ParamID
par.Vm_opt       = 0.007697812500000;       % 0.00924 [m^3] Volume of the intake manifold.
par.lambdalw_opt = 1.03799;                 % [-] Volumetric efficiency, speed coefficient

% Engine Air Mass Flow (Identified 2025-10-30)
par.gamma_0 = 0.618393359227122;            % 0.6 [-]
par.gamma_1 = 0.001044117625400;            % 0.002 [s/rad]

% Engine Air Mass Flow (Identified 2025-11-04) Using dynamic Data
%par.gamma_0 = 0.642914618593256;            % 0.6 [-]
%par.gamma_1 = 0.000944465719636;            % 0.002 [s/rad]

% Engine Air Mass Flow (Identified 2025-11-04) Using dynamic Data studentId_0026
%par.gamma_0 = 0.645745153618093;            % 0.6 [-]
%par.gamma_1 = 0.000855059379412;            % 0.002 [s/rad]

% Engine Torque Generation
par.eta_0   = 0.457492119;          % 0.3 [-]
par.eta_1   = -0.000077677;         % -3e-4 [s/rad]
par.beta_0  = 19.043110974;            % 7 [Nm]
par.lambda_AFR = 1;         % [-] (assuming air-fuel ratio is 1, as stated in the document)

% Engine Inertia
par.THETA_e = 0.2;          % 2 [kg*m^2] Inertia



%% MODEL INITIAL CONDITIONS:
%par.pinit       = IdData.p.signals.values(1); % [Pa] Initial condition for pressure state are first values of Data
par.pinit       = 2e+4;           % [Pa]       For testing
par.thetainit   = par.theta_in;     % [K]        Initial condition for temperature state is (well) guessed
par.omega_einit = 100;              % [rad/s] Innit for Engine Inertial Intergrator
par.mdot_betainit = 5e-4;           % initial mass outflow from intake manifold

% Define Simulation Parameters. They are set for all "sim"-commands
par.sim_opt     = simset( 'SrcWorkspace','current','FixedStep',1e-2,'Solver','ode1'); 
% use a fixed step size, this is the same stepsize as in the measurement.
% Use current worspace option in order to let the simulation in the file
% modelerror look for parameters in its own workspace and not in the base
% matlab workspace.

%% Options

% There are 2 models that produce the same output, but they are built in
% different ways.

% manifold_StdLayout:
% This is how beginners often create their models. You can
% check, it gives the same results as the model "manifold_NiceLayout".

% manifold_NiceLayout:
% This layout looks more comparplicated at first but it is much
% more intuitive to work with, especially when debugging. Each integrator
% represents a differential equation and one can see without any
% distractions how each signal enters the system.

% Choose the model you want to simulate here:
par.ModNam = 'manifold_StdLayout';
% par.ModNam = 'manifold_NiceLayout';

% Set to 1 to create a figure in the modelerror file
par.enablePlot = 1;

%Defining the step size for the simulation
par.stepSize = 1e-3;        % [s] 

%% DEFINE OPERATING POINTS
Pade.states.delta_u_zeta = [0,0,0,0];
Pade.states.mdot_beta_omega_e = [0,0,0,0];
Lin.op.states = [1, ... 
    Pade.states.delta_u_zeta, ... 
    1, ...
    Pade.states.mdot_beta_omega_e];
Lin.op.u = [1,1];

% Define the validation data input
%load("studentId_0026.mat");

%% NOMINAL OPERATING CONDITION
Nom.u_alpha = 1.9;
Nom.delta_u_zeta = 30;

% The system reaction for the steady state values will be 
% written back to the workspace under the name of ONM_NOM_OUT.Nom_xxx
% Here are the default ones so the NNM can runs, but once the main script
% is executed, new values will be written onto the Workspace
Nom.omega_e = 100;
Nom.p_m = 7.919278676299114e+03;
Nom.theta_m = 2.950000000000091e+02;




%% PADE APPROXIMATION SS-BLOCK MATRIX ABCD
Pade.tau_ips.time    = 0.03738;
Pade.tau_seg_2.time  = 0.007476; 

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

%% PLANT EXTENSION

Exten.K_I = 0.5;

Exten.A_e = [0];
Exten.B_e = [1 0];
Exten.C_e = [Exten.K_I; 0];
Exten.D_e = [1 0;
            0 1];

% New System matrices is calculated in the script


%% CONTROLLER

% $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
% Here are the important paramteter to tune the controller
% r1 is the cost for using the u_alha
% r2 is the cost for using the delta_u_zeta
CTR.r1 = 0.1;
CTR.r2 = 0.005;

CTR.R = [CTR.r1 0;
     0 CTR.r2];


ISCS.omega_e_desired = 120;
ISCS.noise_power = 0;