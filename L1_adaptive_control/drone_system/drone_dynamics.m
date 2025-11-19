function sdot = drone_dynamics(s, u, ext_fm, Param)
%HEXACOPTER_DYNAMICS 이 함수의 요약 설명 위치
% s(1) ~ s(3)   : px, py, pz
% s(4) ~ s(6)   : vx, vy, vz
% s(7) ~ s(10)  : qw, qx, qy, qz
% s(11) ~ s(13) : wx, wy, wz


% 1. Get current state
p = s(1:3);
v = s(4:6);
q = s(7:10)/sqrt(s(7:10)'*s(7:10));
w = s(11:13);

% Angular velocity in quaternion form
w_quat = [0, s(11), s(12), s(13)]';


% 2. Get dynamic parameter

% 2.1 Mass
m = Param.m;

% 2.2 MOI
J = Param.J;
Jxx = J(1,1);
Jyy = J(2,2);
Jzz = J(3,3);

J_inv = diag([1/Jxx, 1/Jyy, 1/Jzz]);

% 2.3 Center of mass
rx = Param.rx;
ry = Param.ry;
rz = Param.rz;

% 3. Get control input
f = u(1);
f_vec = [0;0;f];
M = [u(2), u(3), u(4)]';
g = 9.81;
g_vec = [0;0;-g];

f_ext = ext_fm(1:3);
tau_ext = ext_fm(4:6);

dpdt = v;
dvdt = 1/m*(quaternion_to_Rotm(q)*f_vec + f_ext) + g_vec;


r_cross_f = [ry*u(1), -rx*u(1), 0]';

dqdt = 0.5*otimes(q,w_quat);
dwdt = J_inv*(M - cross(w,J*w) + r_cross_f + tau_ext);

sdot = [dpdt;
        dvdt;
        dqdt;
        dwdt];

end