clear all
close all

l = 0.265;

l1x = l*sin(pi/3);
l2x = 0;
l3x = -l*sin(pi/3);

l4x = -l*sin(pi/3);
l5x = 0;
l6x = l*sin(pi/3);

l1y = l*cos(pi/3);
l2y = l;
l3y = l*cos(pi/3);

l4y = -l*cos(pi/3);
l5y = -l;
l6y = -l*cos(pi/3);

C_mt = 0.01569;

K_forward = [1,    1,    1,    1,    1,    1;
             l1y,  l2y,  l3y,  l4y,  l5y,  l6y;
             -l1x, -l2x, -l3x, -l4x, -l5x, -l6x;
             C_mt, -C_mt, C_mt,-C_mt, C_mt,-C_mt];

K_rank = rank(K_forward);

[U S V] = svd(K_forward);

S_inv = zeros(4, 6);

for i = 1:K_rank
    S_inv(i,i) = 1/S(i,i);
end

K_inv = V*S_inv'*U'

K_pinv = pinv(K_forward)

u = [20;0;2;0]

T = K_inv*u

CT = 1.465e-7;
T_again = zeros(6,1);
for i=1:6
    rpm(i) = sqrt(T(i)/CT);
    T_again(i) = rpm(i)^2*CT;
end

rpm

K_forward*T_again