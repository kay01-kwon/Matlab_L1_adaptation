function z_hat_dot = discrete_state_predictor(state_meas, z_hat, ...
    u_BL, u_L1, ...
    sigma_m, sigma_um, ...
    dt, Param)
%STATE_PREDICTOR 이 함수의 요약 설명 위치
% state_meas: p, v, q, w
% z_hat: v_hat, w_hat
% u_BL: thrust, moment in 4 x 1
% u_L1: L1 adaptive control for matched uncertainties (thrust, moment) in 4 x 1
% sigma_m: Matched uncertainties (thrust, moment) in 4 x 1
% sigma_um: Unmatched uncertainties (Force in x and y components)
% Param: Dynamics param (m and MOI) and Hurwitz matrix in 6 x 6

% 1. state_meas: p, v, q, w
v = state_meas(4:6);
q = state_meas(7:10);
w = state_meas(11:13);

% 2. z state variable
z = [v;w];
z_tilde = z_hat - z;


% 3. Get parameter
%   3.1 Mass and MOI (3x3)
m = Param.m;
J = Param.J;
inv_J = diag([1/J(1,1), 1/J(2,2), 1/J(3,3)]);
%   3.2 Hurwitzh matrix (6x6)
As = Param.As;

% 4. Get control input
T_BL = u_BL(1);
M_BL = u_BL(2:4);

% 5. Gravity vector
g = -9.81;
g_vec = [0;0;g];


R_B_I = quaternion_to_Rotm(q);

% Extract unit vector from rotation matrix
e_x_B = R_B_I(:,1);
e_y_B = R_B_I(:,2);
e_z_B = R_B_I(:,3);

f_trans = g_vec + T_BL/m*e_z_B;
f_rot = inv_J*M_BL;

f = [f_trans;f_rot];

g = [1/m*e_z_B, zeros(3,3);
    zeros(3,1), inv_J];

g_perp = [1/m*e_x_B, 1/m*e_y_B;
        zeros(3,1), zeros(3,1)];

z_hat_dot = f + (g*(u_L1 + sigma_m) + g_perp*sigma_um + As*z_tilde)*dt;

end