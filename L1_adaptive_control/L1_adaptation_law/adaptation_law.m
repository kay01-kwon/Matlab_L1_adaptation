function sigma_hat = adaptation_law(z_hat, state_meas, dt, Param)
%ADAPTATION_LAW 이 함수의 요약 설명 위치
%   자세한 설명 위치

As = Param.As;

As_inv = zeros(6,6);

for i = 1:6
    As_inv(i,i) = 1/As(i,i);
end

v = state_meas(4:6);
q = state_meas(7:10);
w = state_meas(11:13);

z = [v;w];

z_tilde = z_hat - z;

exp_As_dt = zeros(6,6);

for i = 1:6
    exp_As_dt(i,i) = exp(As(i,i)*dt);
end

mu = exp_As_dt*z_tilde;

Phi = As_inv *(exp_As_dt - eye(6));
Phi_inv = zeros(6,6);

for i = 1:6
    Phi_inv(i,i) = 1/Phi(i,i);
end
G_inv = get_G_inv(q, Param);

sigma_hat = -G_inv*Phi_inv*mu;


end