eg = [0 1 0];

% Robot parameters
m1 = 3; % Mass link 1 
m2 = 3; % Mass link 2
m3 = 3; % Mass link 3
l1 = 1/3; % Lenght link 1
l2 = 1/3; % Lenght link 2
l3 = 1/3; % Lenght link 3
mx1 = m1*l1/2 ; % Mass moment first order 1
mx2 = m2*l2/2 ; % Mass moment first order 2
mx3 = m3*l3/2 ; % Mass moment first order 3
I1 = 4/12*m1*l1^2; %Mass moment of Inertia 1
I2 = 4/12*m2*l2^2; %Mass moment of Inertia 2
I3 = 4/12*m3*l3^2; %Mass moment of Inertia 3

% Library
addpath('3DOF_library');
%%
Kf = 0.1;        % low friction recommended from Task 2.2.4 on
Kf_4s = 10;      % Task 2.2.2: fastest standstill in the sweep (5.10 s, ||qdot|| < 0.01 rad/s); 4 s not reachable
% Joint PD stiffness (used by "Joint PD" and "Joint PD (double diag.)").
% Must be symmetric positive definite (chol(Kp) in Task 3.2.4).
Kp = diag([100, 100, 100]);
% Kp = diag([100, 60, 20]);   % non-uniform Kp for testing Task 3.2.4: with Kp = k*I,
%                             % R = sqrt(k)*I and the Cholesky step is trivial
Kd = diag([10, 10, 4]);       % constant damping, "Joint PD" (Task 3.2.2)
zeta = 1.0;                   % damping factor, "Joint PD (double diag.)" (Task 3.2.4)
q0 = deg2rad([-60, -30, 20]);

%% Section 4: translational Cartesian impedance ("Cartesian Impedance (transl.)")
x_d = [0.5; 0.5];             % desired TCP position [m]
Kx  = diag([500, 500]);       % Cartesian stiffness [N/m]
Dx  = diag([50, 50]);         % Cartesian damping [Ns/m]

%% Section 5: wall and collision observer
wall_on  = 0;                 % 1: wall acts on the robot (plant), 0: no wall
wall_x0  = [-0.5, 0];         % point on the wall [m]
wall_w   = [1, 0];            % wall normal (points away from the wall side) [-]
K_I      = 50 * eye(3);       % observer gain [1/s]
noise_on = 0;                 % 1: measurement noise on q, qdot used by the observer
noise_q_std  = 1e-3;          % std. dev. of q noise [rad]
noise_qd_std = 1e-2;          % std. dev. of qdot noise [rad/s]
Ts_noise     = 1e-3;          % noise sample time [s]

%% Section 6: inverse kinematics ("IK + Joint PD" and invkin.slx)
x_d_ik    = [0.93; 0.19; deg2rad(35)];   % desired TCP pose [x; y; phi] [m, m, rad]
ik_method = 1;                % 1: Newton (J^-1), 2: gradient (J^T)
ik_gain   = 0.5;              % step gain K of the IK iteration [-]
ik_iter   = 20;               % IK iterations per time step (IK + Joint PD block)
% invkin.slx (Task 6.2.1 / 6.2.2)
q0_ik      = deg2rad([0; -15; 35]);      % initial guess [rad]
K_newton   = 0.5;             % step gain, Newton method [-]
K_gradient = 0.3;             % step gain, gradient method [-] (diverges for K >= 0.5)
n_ik       = 20000;           % number of iterations (gradient method converges slowly)