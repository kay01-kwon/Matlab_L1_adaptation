function T_rotors = control_allocation(collective_force, moment_input, Param, ThrustParam)
%FM_TO_THURST 이 함수의 요약 설명 위치
% Mapping from collective force and moment input
% to rotor's thrusts

% Arm length
l = Param.l;

l1x = l*sin(pi/3);
l2x = l*sin(pi/3);

l4x = -l*sin(pi/3);
l5x = -l*sin(pi/3);

l3x = 0;
l6x = 0;

l1y = l*cos(pi/3);
l6y = l;
l5y = l*cos(pi/3);

l2y = -l*cos(pi/3);
l3y = -l;
l4y = -l*cos(pi/3);

C_m = ThrustParam.C_m;

K_forward = [1,    1,    1,    1,    1,    1;
             l1y,  l2y,  l3y,  l4y,  l5y,  l6y;
             -l1x, -l2x, -l3x, -l4x, -l5x, -l6x;
             C_m, -C_m, C_m,-C_m, C_m,-C_m];

K_rank = rank(K_forward);

[U S V] = svd(K_forward);

S_inv = zeros(4, 6);

for i = 1:K_rank
    S_inv(i,i) = 1/S(i,i);
end

K_inverse = V*S_inv'*U';

% K_inverse = pinv(K_forward);

force_moment = [collective_force;moment_input];
T_rotors = K_inverse*force_moment;
end