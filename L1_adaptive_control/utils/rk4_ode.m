function s_next = rk4_ode(dsdt, s0, curr_time, prev_time)
% Customized rungee kutta 4th order ordinary differential equation solver
% 

dt = curr_time - prev_time;
t0 = prev_time;
tm = prev_time + 0.5*dt;
tf = prev_time + dt;

K1 = dsdt(t0, s0);
K2 = dsdt(tm, s0 + 0.5*K1*dt);
K3 = dsdt(tm, s0 + 0.5*K2*dt);
K4 = dsdt(tf, s0 + K3*dt);

s_next = s0 + 1/6*(K1 + 2*K2 + 2*K3 + K4)*dt;

end