clc
clear all
close all

addpath('drone_system')
addpath('pd_controller')
addpath('L1_adaptation_law')
addpath('utils')

% 1. Initial state setup
p_init = zeros(3,1);
v_init = zeros(3,1);
q_init = [1, 0, 0, 0]';
w_init = zeros(3,1);

s_init = [p_init; v_init; q_init; w_init];


% 2. Dynamic parameters setup
Param.m = 3.0;
Param.J = diag([0.062, 0.062, 0.080]);
Param.rx = 0.02;
Param.ry = 0.01;
Param.rz = 0;
Param.l = 0.265;
Param.As = -5*eye(6);
g = -9.81;

% 3. Controller and estimator parameters
% 3.1 Controller gain
GainParam.Kp_trans = diag([6,6,6]);
GainParam.Kd_trans = diag([4, 4, 4]);
GainParam.Ki_trans = diag([0.01,0.01,0.01]);

GainParam.Kp_orien = diag([3,3,0.15]);
GainParam.Kd_orien = diag([0.52, 0.52, 0.08]);


% 4. Thurst Parameter
% 4.1 Min max thrust
ThrustParam.max_thrust = -0.900*g;
ThrustParam.min_thrust = -0.05*g;
% 4.1 Moment constant (C_m * thurst -> Moment along z axis)
ThrustParam.C_m = 0.01569;

% 5. control input initialization and reference
u_init = [-Param.m*g, 0, 0, 0]';
ref = [0;0;1;0];
T_rotors_clamped = zeros(6,1);

% 6. Time setup
dt = 0.010;
tf = 60;
time = 0:dt:tf;
N = length(time);



% 7. Array to store the state variables
s_array = zeros(13,N);
psi_array = zeros(1,N);

s_curr = zeros(13,1);
s_curr(7) = 1;
s_prev = s_curr;

ext_prev = zeros(6,1);

f_ext_array = zeros(3,N);
tau_ext_array = zeros(3,N);

f_ext_opt_array = zeros(3,N);
tau_ext_opt_array = zeros(3,N);


u_L1 = zeros(4,1);
sigma_m = zeros(4,1);
sigma_um = zeros(2,1);
freq_cutoff = 60;

z_hat_init = zeros(6,1);

u_L1_array = zeros(4,N);
u_BL_array = zeros(4,N);
u_combined_array = zeros(4,N);

ext_fm_array = zeros(6,N);


for i = 1:N-1

    dt = time(i+1) - time(i);

    if i == 1
        u_BL = u_init;
    end


    z_hat_init = rk4_ode(@(t,z_hat_var) state_predictor(s_init, z_hat_var, ...
        u_BL, u_L1, sigma_m, sigma_um, Param), ...
        z_hat_init, time(i+1), time(i));

    sigma_hat = adaptation_law(z_hat_init, s_init, dt, Param);

    sigma_m = sigma_hat(1:4);
    sigma_um = sigma_hat(5:6);


    for j = 1:4
        lpf = low_pass_filter(u_L1(j), sigma_m(j), dt, freq_cutoff);
        u_L1(j) = -lpf;
    end


    u_init = u_BL + u_L1;

    u_BL_array(:,i) = u_BL;
    u_L1_array(:,i) = u_L1;

    u_BL = pd_controller(s_init, ref, dt, GainParam, Param);

    s_prev = s_init;
    
    T_rotors = control_allocation(u_init(1),u_init(2:4), Param, ThrustParam);
    
    for j = 1:6
        T_rotors_clamped(j) = clamp(T_rotors(j), ThrustParam);
    end

    u_control = rotor_thrusts_to_control_input(T_rotors_clamped, Param, ThrustParam);

    u_combined_array(:,i) = u_control;

    q_prev = s_prev(7:10);

    ext_fm = zeros(6,1);
    
    ext_fm(4) = 0.2*cos(0.5*time(i));
    ext_fm(5) = 0.1*sin(0.8*time(i));

    ext_fm_array(:,i) = ext_fm;

    s_init = rk4_ode(@(t,s) drone_dynamics(s, u_control, ext_fm, Param), ...
        s_init, time(i+1), time(i));
    s_curr = s_init;

    s_array(:,i+1) = s_init;
    rpy = quat2eul(s_init(7:10)');
    psi_array(i+1) = rpy(1);



end

r_off = [Param.rx;Param.ry;0];

W = [0;0;Param.m * 9.81];

tau_off = -cross(r_off, W);

tau_off_vec = zeros(3,N);
tau_off_vec(1,:) = tau_off(1) - ext_fm_array(4,:);
tau_off_vec(2,:) = tau_off(2) - ext_fm_array(5,:);


figure(1)
subplot(4,1,1)
plot(time, s_array(1,:),Linewidth=2);
title('p_{x}-t')
xlabel('t (s)')
ylabel('p_{x} (m)')
ylim([-1. 1.])
grid on;


subplot(4,1,2)
plot(time, s_array(2,:),Linewidth=2);
title('p_{y}-t')
xlabel('t (s)')
ylabel('p_{y} (m)')
ylim([-1 1])
grid on;

subplot(4,1,3)
plot(time, s_array(3,:),Linewidth=2)
title('p_{z}-t')
xlabel('t (s)')
ylabel('p_{z} (m)')
ylim([-0.1 1.3])
grid on;

subplot(4,1,4)
plot(time, psi_array*180/pi,Linewidth=2)
title('$\psi$-t',Interpreter='latex')
xlabel('t (s)')
ylabel('$\psi (deg)$',Interpreter='latex')
ylim([-1 1])
grid on;

% exportgraphics(gcf, 'response.png', 'Resolution',600)

figure(2)
subplot(3,1,1)
plot(time(1:N-1), u_BL_array(1,1:N-1), LineWidth=2)
title('$T_{BL}$', Interpreter='latex')
xlabel('t (s)')
ylabel('$T_{BL}$ (N)', Interpreter='latex')
grid on

subplot(3,1,2)
plot(time(1:N-1), u_L1_array(1,1:N-1), LineWidth=2)
title('$T_{\mathcal{L}1}$', Interpreter='latex')
xlabel('t (s)')
ylabel('$T_{\mathcal{L}1}$ (N)', Interpreter='latex')
grid on

subplot(3,1,3)
plot(time(1:N-1), u_combined_array(1,1:N-1), LineWidth=2)
title('$T_{BL}+T_{\mathcal{L}1}$', Interpreter='latex')
xlabel('t (s)')
ylabel('$T_{BL}+T_{\mathcal{L}1}$ (N)', Interpreter='latex')
grid on

% exportgraphics(gcf,'thrust_input.png','Resolution',600)

figure(3)
subplot(3,1,1)
plot(time(1:N-1), u_combined_array(2,1:N-1), LineWidth=2)
hold on;
plot(time(1:N-1), tau_off_vec(1,1:N-1), LineStyle="--", LineWidth=2)
title('$M_{x,BL}+M_{x,\mathcal{L}1}$', Interpreter='latex')
xlabel('t (s)')
ylabel('$M_{x,BL}+M_{x,\mathcal{L}1}$ (Nm)', Interpreter='latex')
legend('M_{x, control}','M_{x, model mismatch}')
grid on

subplot(3,1,2)
plot(time(1:N-1), u_combined_array(3,1:N-1), LineWidth=2)
hold on;
plot(time(1:N-1), tau_off_vec(2,1:N-1), LineStyle="--", LineWidth=2)
title('$M_{y,BL}+M_{y,\mathcal{L}1}$', Interpreter='latex')
xlabel('t (s)')
ylabel('$M_{y,BL}+M_{y,\mathcal{L}1}$ (Nm)', Interpreter='latex')
legend('M_{y, control}','M_{y, model mismatch}')
grid on

subplot(3,1,3)
plot(time(1:N-1), u_combined_array(4,1:N-1), LineWidth=2)
hold on;
plot(time(1:N-1), tau_off_vec(3,1:N-1), LineStyle="--", LineWidth=2)
title('$M_{z,BL}+M_{z,\mathcal{L}1}$', Interpreter='latex')
xlabel('t (s)')
ylabel('$M_{z,BL}+M_{z,\mathcal{L}1}$ (Nm)', Interpreter='latex')
legend('M_{z, control}','M_{z, model mismatch}')
grid on

% exportgraphics(gcf,'moment_input.png','Resolution',600)