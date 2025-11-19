function control_input = pd_controller(s, ref, dt ,GainParam, Param)
%PD_CONTROLLER 이 함수의 요약 설명 위치
% s(1) ~ s(3)   : px, py, pz
% s(4) ~ s(6)   : vx, vy, vz
% s(7) ~ s(10)  : qw, qx, qy, qz
% s(11) ~ s(13) : wx, wy, wz

% ref(1) ~ ref(3) : x_ref, y_ref, z_ref
% ref(4) : yaw_ref 

persistent I_trans;

if isempty(I_trans)
    I_trans = zeros(3,1);
end

J = Param.J;

% 1. Get Gain matrix
Kp_trans = GainParam.Kp_trans;
Kd_trans = GainParam.Kd_trans;
Ki_trans = GainParam.Ki_trans;

Kp_orien = GainParam.Kp_orien;
Kd_orien = GainParam.Kd_orien;

% 2. Get state and reference
p = s(1:3);
v = s(4:6);
q = s(7:10);
w = s(11:13);

p_ref = ref(1:3);
v_ref = zeros(3,1);
yaw_ref = ref(4);

u_des = zeros(4,1);

g = 9.81;
g_vec = [0, 0, -g]';
m = Param.m;

% 3. Compute error
p_err = p - p_ref;
v_err = v - v_ref;
I_trans = I_trans + dt*p_err;

% 4. Compute the desired force in 3 dimension
f_des = - Kp_trans*p_err - Kd_trans*v_err - Ki_trans*I_trans - m*g_vec;

f_input = sqrt(f_des'*f_des);

% 5. Get the direction of the force
r = f_des/sqrt(f_des'*f_des);

% 6. From the desired force direction
% compute the desired quaternion
cos_half_phi = sqrt((1+r(3))/2);
sin_half_phi = sqrt((1-r(3))/2);

if 1 - r(3)^2 > 1e-30
    a = 1/sqrt(1-r(3)^2)*[-r(2),r(1),0]';
else
    a = zeros(3,1);
end
q_a = [cos_half_phi; a*sin_half_phi];
q_psi = [cos(yaw_ref/2);0;0;sin(yaw_ref/2)];
q_des = otimes(q_a,q_psi);

% To prevent double quaternion, multiply 
% the sign of quaternion along w axis
q_err = otimes(conjugate(q_des),q);
q_err_vec = sign(q_err(1))*q_err(2:4);

M_input = -Kp_orien * q_err_vec - Kd_orien * w + cross(w,J*w);


control_input = [f_input; M_input];

assert(~any(isnan(I_trans)))

end