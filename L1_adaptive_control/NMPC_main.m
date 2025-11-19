clear all
close all

addpath('drone_system')
addpath('nmpc_controller\ocp')
addpath('nmpc_controller\model')

check_acados_requirements()


% 1. Initial state setup
p_init = zeros(3,1);
v_init = zeros(3,1);
q_init = [1, 0, 0, 0]';
w_init = zeros(3,1);

s_init = [p_init; 
          v_init;
          q_init;
          w_init];


% 2. Dynamic parameters setup
Param.m = 2.9;
Param.J = diag([0.052, 0.052, 0.070]);
Param.rx = 0;
Param.ry = 0;
Param.rz = 0;
Param.l = 0.265;
g = 9.81;

% 3. Control Gain
Qmat = diag([2,2,2, ...                 % px py pz
             1,1,1, ...                 % vx vy vz
             0, 0.7, 0.7, 0.7, ...      % qw, qx, qy, qz
             0.05, 0.05, 0.05 ...       % wx, wy, wz
             ]);

Rmat = diag([0.01, 0.01, ...
             0.01, 0.01, ...
             0.01, 0.01 ...
             ]);

% 4. Thurst Parameter
% 4.1 Min max thrust
ThrustParam.max_thrust = 0.900*g;
ThrustParam.min_thrust = 0.02*g;
% 4.1 Moment constant (C_m * thurst -> Moment along z axis)
ThrustParam.C_m = 0.01569;

% 5. control input initialization and reference
u_init = [Param.m*g, 0, 0, 0]';
ref = [0;0;1;0];
T_rotors_clamped = zeros(6,1);

ocp_solver_obj = hexa_ocp_solver(10,0.1,Qmat,Rmat,Param,ThrustParam);

% 6. Time setup
dt = 0.005;
tf = 60;
time = 0:dt:tf;
N = length(time);



% 7. Array to store the state variables
s_array = zeros(13,N);
psi_array = zeros(1,N);

for i = 1:N-1

    ext_fm = zeros(6,1);

    dt = time(i+1) - time(i);

    [T_rotors, status] = ocp_solver_obj.ocp_solve(s_init, ref);
    
    % Convert from thrust into force and moment
    u_control = forward_dynamics(T_rotors, Param, ThrustParam);
    
    s_init = rk4_ode(@(t,s) drone_dynamics(s, u_control, ext_fm, Param), ...
        s_init, time(i+1), time(i));

    s_array(:,i+1) = s_init;
    rpy = quat2eul(s_init(7:10)');
    psi_array(i+1) = rpy(1);

end

figure(1)
subplot(4,1,1)
plot(time, s_array(1,:));
title('p_{x}-t')

subplot(4,1,2)
plot(time, s_array(2,:));
title('p_{y}-t')

subplot(4,1,3)
plot(time, s_array(3,:))
title('p_{z}-t')

subplot(4,1,4)
plot(time, psi_array)
title('$\psi_{z}$-t',Interpreter='latex')