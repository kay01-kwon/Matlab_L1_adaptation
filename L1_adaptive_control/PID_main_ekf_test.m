clc
clear all
close all

addpath('drone_system')
addpath('pd_controller')
addpath('ekf_estimator')
addpath('dynamic_parameter_estimator')

custom_blue = [0.07, 0.62, 1.00];
custom_green = [0, 0.39, 0];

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
Param.J = diag([0.062, 0.062, 0.080]);
Param.rx = 0.010;
Param.ry = -0.020;
% Param.rx = 0;
% Param.ry = 0;
Param.rz = 0;
Param.l = 0.265;
g = 9.81;

% 3. Controller and estimator parameters
% 3.1 Controller gain
GainParam.Kp_trans = diag([6,6,6]);
GainParam.Kd_trans = diag([4.7,4.7,4.7]);
GainParam.Ki_trans = diag([0.01,0.01,0.01]);

GainParam.Kp_orien = diag([3,3,0.05]);
GainParam.Kd_orien = diag([0.52, 0.52, 0.025]);

% 3.2 SQP estimator parameters
Param_nom.m = 2.9;
Param_nom.J = diag([0.052, 0.052, 0.070]);
Q = diag([1000, 1000, 1000, ... % px py pz
    700, 700, 700, ...          % vx vy vz
    1000, 1000, 1000, 1000, ... % qw qx qy qz
    500, 500, 500 ...           % wx wy wz
    ]);
R = 0.001*eye(6);

tol = 1e-5;
maxIter = 30;

% 3.3 Dynamic parameter setup
p_threshold = 0.050;
v_threshold = 0.050;
w_threshold = 0.010;

m_est = Param_nom.m;
m_var = 0.500^2;

r_est = zeros(2,1);
P_r = diag([0.020^2, 0.020^2]);


% 4. Thurst Parameter
% 4.1 Min max thrust
ThrustParam.max_thrust = 0.900*g;
ThrustParam.min_thrust = 0.05*g;
% 4.1 Moment constant (C_m * thurst -> Moment along z axis)
ThrustParam.C_m = 0.01569;

% 5. control input initialization and reference
u_init = [Param.m*g, 0, 0, 0]';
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

time_disturbance_start = 4;

m_est_array = Param_nom.m*ones(1,N);
m_var_array = m_var*ones(1,N);
r_est_array = zeros(2,N);
rx_var_array = 0.020^2*ones(1,N);
ry_var_array = 0.020^2*ones(1,N);

% sigma = [0.010;   % px
%          0.010;   % py
%          0.010;   % pz
%          0.010;   % vx
%          0.010;   % vy
%          0.010;   % vz
%          0.003;   % qw
%          0.003;   % qx
%          0.003;   % qy
%          0.003;   % qz
%          0.006;  % wx
%          0.006;  % wy
%          0.006;  % wz
%          ];

sigma = zeros(13,1);

obs = s_curr;

ext_queue = [zeros(6,1)];
ext_filtered = zeros(6,1);

s_opt = zeros(13,1);
s_opt(7) = 1;

computational_load_ms = zeros(N-1,1);


J_nom_inv = diag([1/Param_nom.J(1,1), ...
                  1/Param_nom.J(2,2), ...
                  1/Param_nom.J(3,3)]);
lhs_yy = [];
lhs_xx = [];
lhs_zz = [];

H_yy = [];
H_xx = [];
H_zz = [];

J_yy_est = Param_nom.J(2,2);
J_xx_est = Param_nom.J(1,1);
J_zz_est = Param_nom.J(3,3);

var_J_yy = 0.010^2;
var_J_xx = 0.010^2;
var_J_zz = 0.010^2;

J_yy_est_array = Param_nom.J(2,2)*ones(1,N);
J_xx_est_array = Param_nom.J(1,1)*ones(1,N);
J_zz_est_array = Param_nom.J(3,3)*ones(1,N);

var_J_yy_array = var_J_yy*ones(1,N);
var_J_xx_array = var_J_xx*ones(1,N);
var_J_zz_array = var_J_zz*ones(1,N);

wdot_array = zeros(3,N);

s_old = zeros(10,1);
s_old(1) = 1;

cov_old = 0.01^2*eye(10);

for i = 1:N-1
    
    ext_fm = zeros(6,1);
    
    f_ext_array(:,i+1) = ext_fm(1:3);
    tau_ext_array(:,i+1) = ext_fm(4:6);

    dt = time(i+1) - time(i);

    if i == 1
        u_control = u_init;
    end
    
    % tic;
    [s_pred, cov_pred] = predictEKF(s_old, cov_old, u_control, dt, Param_nom);
    [s_old, cov_old] = measModelEKF(s_pred, cov_pred, obs(7:end));

    u_prev = u_control;


    % ext_opt = s_opt(14:19);
    % ext_prev = ext_opt;
    % 
    % f_ext_opt_array(:,i+1) = ext_opt(1:3);
    % tau_ext_opt_array(:,i+1) = ext_opt(4:6);

    ext_opt = [zeros(3,1);s_old(8:10)];

    s_opt = s_init;


    u_init = pd_controller(s_opt(1:13), ref, ext_opt, dt ,GainParam, Param_nom);

    s_prev = obs;
    
    T_rotors = dynamic_inversion(u_init(1),u_init(2:4), Param, ThrustParam);
    
    for j = 1:6
        T_rotors_clamped(j) = clamp(T_rotors(j), ThrustParam);
    end

    u_control = forward_dynamics(T_rotors_clamped, Param, ThrustParam);

    q_prev = s_prev(7:10);
    e3 = [0;0;1];
    % f_control = quaternion_to_Rotm(q_prev)*u_control(1)*e3

    s_init = rk4_ode(@(t,s) drone_dynamics(s, u_control, ext_fm, Param), ...
        s_init, time(i+1), time(i));

    s_curr = s_init;
    obs = s_init + normrnd(0,sigma);

    s_array(:,i+1) = s_init;
    rpy = quat2eul(s_init(7:10)');
    psi_array(i+1) = rpy(1);


    p_err = s_curr(1:3) - ref(1:3);
    v_err = s_curr(4:6) - zeros(3,1);
    w_err = s_curr(11:13);
    
    p_err_norm = sqrt(p_err'*p_err);
    v_err_norm = sqrt(v_err'*v_err);
    w_err_norm = sqrt(w_err'*w_err);

    if p_err_norm <= p_threshold && v_err_norm <= v_threshold && time(i) <= 10
        [m_est, m_var] = mass_estimator(m_est, m_var, ext_opt(1:3), Param_nom);
        m_est_array(1,i+1) = m_est;
        m_var_array(1,i+1) = m_var;

        [r_est, P_r] = COM_estimator(r_est, P_r, ext_opt(4:6), u_control(1));
        r_est_array(:,i+1) = r_est;
        rx_var_array(1,i+1) = P_r(1,1);
        ry_var_array(1,i+1) = P_r(2,2);
    else
        m_est_array(1,i+1) = m_est;
        m_var_array(1,i+1) = m_var;

        r_est_array(:,i+1) = r_est;
        rx_var_array(1,i+1) = P_r(1,1);
        ry_var_array(1,i+1) = P_r(2,2);
    end
    


    wdot_nom = J_nom_inv*(ext_opt(4:6) ...
                        + u_prev(2:4) ...
                        - cross(s_opt(11:13),Param_nom.J*s_opt(11:13)));

    wdot_array(:,i+1) = wdot_nom;

    if  time(i) >= 10 && time(i) < 20
        ref = [1;
               0;
               1;
               0];
        p = s_opt(11);
        r = s_opt(13);

        if abs(wdot_nom(2)) > 0.5
            hy_1 = [p*r, wdot_nom(2), -p*r];
            H_yy = [H_yy;hy_1];
            lhs_yy = [lhs_yy;u_prev(3) - r_est(1)*u_prev(1)];
            [h_yy_col, h_yy_row] = size(H_yy);
        
            if h_yy_col >= 6
                
                H_yy = H_yy(2:6,:);
                lhs_yy = lhs_yy(2:6);
                [J_yy_est, var_J_yy] = moi_jyy_estimator(J_yy_est, var_J_yy, lhs_yy, H_yy);                
            end
        end

    elseif time(i) <= 30 && time(i) > 20
        ref = [1;
               0.4;
               1;
               0];

        q = s_opt(12);
        r = s_opt(13);

        if abs(wdot_nom(1)) > 0.5
            hx_1 = [wdot_nom(1), -q*r, q*r];
            H_xx = [H_xx;hx_1];
            lhs_xx = [lhs_xx;u_prev(2) + r_est(2)*u_prev(1)];
            [h_xx_col, h_xx_row] = size(H_xx);
        
            if h_xx_col >= 6
                H_xx = H_xx(2:6,:);
                lhs_xx = lhs_xx(2:6);
                [J_xx_est, var_J_xx] = moi_jxx_estimator(J_xx_est, var_J_xx, lhs_xx, H_xx);
            end
        end
        
    elseif time(i) <= 50 && time(i) > 40
        ref = [1;
               0.4;
               1;
               pi/2];

        p = s_opt(11);
        q = s_opt(12);

        if abs(wdot_nom(3)) > 0.2
            hz_1 = [-p*q,p*q,wdot_nom(3)];
            H_zz = [H_zz;hz_1];
            lhs_zz = [lhs_zz;u_prev(4)];
            [h_zz_col, h_zz_row] = size(H_zz);
        
            if h_zz_col >= 6
                H_zz = H_zz(2:6,:);
                lhs_zz = lhs_zz(2:6);
                [J_zz_est, var_J_zz] = moi_jzz_estimator(J_zz_est, var_J_zz, lhs_zz, H_zz);
            end
        end
    end

    J_xx_est_array(i+1) = J_xx_est;
    J_yy_est_array(i+1) = J_yy_est;
    J_zz_est_array(i+1) = J_zz_est;
    var_J_xx_array(i+1) = var_J_xx;
    var_J_yy_array(i+1) = var_J_yy;
    var_J_zz_array(i+1) = var_J_zz;


end


figure(1)
subplot(4,1,1)
plot(time, s_array(1,:),Linewidth=2, Color=custom_blue);
title('p_{x}-t')
xlabel('t (s)')
ylabel('p_{x} (m)')
ylim([-0.1 1.6])
grid on;


subplot(4,1,2)
plot(time, s_array(2,:),Linewidth=2, Color=custom_blue);
title('p_{y}-t')
xlabel('t (s)')
ylabel('p_{y} (m)')
ylim([-0.1 0.6])
grid on;

subplot(4,1,3)
plot(time, s_array(3,:),Linewidth=2, Color=custom_blue)
title('p_{z}-t')
xlabel('t (s)')
ylabel('p_{z} (m)')
ylim([-0.1 1.3])
grid on;

subplot(4,1,4)
plot(time, psi_array*180/pi,Linewidth=2, Color=custom_blue)
title('$\psi$-t',Interpreter='latex')
xlabel('t (s)')
ylabel('$\psi (deg)$',Interpreter='latex')
ylim([-3 130])
grid on;
% exportgraphics(gcf, 'response.png', 'Resolution',600);



figure(2)
subplot(3,1,1)
plot(time, f_ext_opt_array(1,:), LineWidth=2, Color=custom_blue)
hold on
% plot(time, f_ext_array(1,:), LineWidth=2, Color='g', LineStyle='--')
title('$f_{ext,x}$-t',Interpreter='latex')
ylabel('$f_{ext,x}$', Interpreter='latex')
xlabel('t (s)');
grid on;
% legend('est','true',Location='bestoutside')
ylim([-6, 6])

subplot(3,1,2)
plot(time, f_ext_opt_array(2,:), LineWidth=2, Color=custom_blue)
hold on
% plot(time, f_ext_array(2,:), LineWidth=2, Color='g', LineStyle='--')
title('$f_{ext,y}$-t',Interpreter='latex')
ylabel('$f_{ext,y}$', Interpreter='latex')
xlabel('t (s)');
grid on;
% legend('est','true',Location='bestoutside')
ylim([-6 6])

subplot(3,1,3)
plot(time, f_ext_opt_array(3,:), LineWidth=2, Color=custom_blue)
hold on
% plot(time, f_ext_array(3,:), LineWidth=2, Color='g', LineStyle='--')
title('$f_{ext,z}$-t',Interpreter='latex')
ylabel('$f_{ext,z}$', Interpreter='latex')
xlabel('t (s)');
grid on;
% legend('est','true',Location='bestoutside')
ylim([-12 0.1])
% exportgraphics(gcf, 'est_force.png', 'Resolution',600);

figure(3)
subplot(3,1,1)
plot(time, tau_ext_opt_array(1,:), LineWidth=2, Color=custom_blue)
hold on
% plot(time, tau_ext_array(1,:), LineWidth=2, Color='g', LineStyle='--')
title('$\tau_{ext,x}$-t',Interpreter='latex')
ylabel('$\tau_{ext,x}$', Interpreter='latex')
xlabel('t (s)');
grid on;
% legend('est','true',Location='bestoutside')
ylim([-1.1 0.1])

subplot(3,1,2)
plot(time, tau_ext_opt_array(2,:), LineWidth=2, Color=custom_blue)
hold on
% plot(time, tau_ext_array(2,:), LineWidth=2, Color='g', LineStyle='--')
title('$\tau_{ext,y}$-t',Interpreter='latex')
ylabel('$\tau_{ext,y}$', Interpreter='latex')
xlabel('t (s)');
grid on;
% legend('est','true',Location='bestoutside')
ylim([-1.1 0.1])

subplot(3,1,3)
plot(time, tau_ext_opt_array(3,:), LineWidth=2, Color=custom_blue)
hold on
% plot(time, tau_ext_array(3,:), LineWidth=2, Color='g', LineStyle='--')
title('$\tau_{ext,z}$-t',Interpreter='latex')
ylabel('$\tau_{ext,z}$', Interpreter='latex')
xlabel('t (s)');
grid on;
% legend('est','true',Location='bestoutside')
ylim([-0.1 0.2])
% exportgraphics(gcf, 'est_moment.png', 'Resolution',600);

figure(4)
subplot(3,1,1)
plot(time, m_est_array, Linewidth=2, Color=custom_blue)
hold on;
plot(time, Param.m*ones(1,N), LineWidth=2, Color=custom_green, LineStyle='--')
grid on;
title('$m_{est}$-t',Interpreter='latex')
xlabel('t (s)');
ylabel('$m_{est}$ (kg)',Interpreter='latex')
ylim([2.8, 3.6])
legend('est','true',location='bestoutside')

subplot(3,1,2)
plot(time, r_est_array(1,:), Linewidth=2, Color=custom_blue);
hold on;
plot(time, Param.rx*ones(1,N), LineWidth=2, Color=custom_green, LineStyle='--')
grid on;
title('$r_{off,x}$-t',Interpreter='latex')
xlabel('t (s)');
ylabel('$r_{off,x}$ (m)',Interpreter='latex')
ylim([-0.010 0.02])
legend('est','true',location='bestoutside')

subplot(3,1,3)
plot(time, r_est_array(2,:), Linewidth=2, Color=custom_blue)
hold on;
plot(time, Param.ry*ones(1,N), LineWidth=2, Color=custom_green, LineStyle='--')
grid on;
title('$r_{off,y}$-t',Interpreter='latex')
xlabel('t (s)');
ylabel('$r_{off,y}$ (m)',Interpreter='latex')
ylim([-0.030, 0.010])
legend('est','true',location='bestoutside')
% exportgraphics(gcf, 'est_param.png', 'Resolution',600);

% figure(5)
% subplot(3,1,1)
% plot(time, J_yy_est_array, Linewidth=2, Color=custom_blue);
% hold on
% plot(time, Param.J(2,2)*ones(1,N), Linewidth=2, Color=custom_green, LineStyle='--')
% title('$J_{yy}$ - t', Interpreter='latex')
% xlabel('t (s)')
% ylabel('$J_{yy}$ $(kg\cdot m^2)$',Interpreter='latex');
% grid on;
% ylim([0.040 0.070])
% legend('est', 'true', location='bestoutside')
% 
% subplot(3,1,2)
% plot(time, J_xx_est_array, Linewidth=2, Color=custom_blue);
% hold on
% plot(time, Param.J(1,1)*ones(1,N), Linewidth=2, Color=custom_green, LineStyle='--')
% title('$J_{xx}$ - t', Interpreter='latex')
% xlabel('t (s)')
% ylabel('$J_{xx}$ $(kg\cdot m^2)$',Interpreter='latex');
% grid on;
% ylim([0.040 0.070])
% legend('est', 'true', location='bestoutside')
% 
% subplot(3,1,3)
% plot(time, J_zz_est_array, Linewidth=2, Color=custom_blue);
% hold on
% plot(time, Param.J(3,3)*ones(1,N), Linewidth=2, Color=custom_green, LineStyle='--')
% title('$J_{zz}$ - t', Interpreter='latex')
% xlabel('t (s)')
% ylabel('$J_{zz}$ $(kg\cdot m^2)$',Interpreter='latex');
% grid on;
% legend('est', 'true', location='bestoutside')
% ylim([0.060 0.090])
% exportgraphics(gcf, 'est_param2.png', 'Resolution', 600);

% figure(6)
% histogram(computational_load_ms)
% title('Distribution of computational time')
% xlabel('time (ms)')
% ylabel('occurance')
% % exportgraphics(gcf, 'computational_load_ms.png','Resolution', 600)
% 
% figure(7)
% histogram(computational_load_ms(2:end))
% title('Distribution of computational time')
% xlabel('time (ms)')
% ylabel('occurance')
% exportgraphics(gcf, 'computational_load_ms_wo_init.png','Resolution',600)