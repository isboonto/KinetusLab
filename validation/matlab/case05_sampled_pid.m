function R = case05_sampled_pid
%CASE05  Sampled PID (Ts = 10 ms, output limited to +-8 N, anti-windup) on the mass-spring-damper, r = 0.1 m.
Kp = 200; Ki = 400; Kd = 20; Tf = 1/200; Ts = 0.01; umax = 8; r = 0.1;
h = 0.002; every = round(Ts/h);
P = c2d(ss([0 1; -20 -2], [0; 1], [1 0], 0), h);        % exact: the force is held
T = load_kl('pid_msd'); n = height(T);
x = [0; 0]; I = 0; D = 0; yold = 0; u = 0; y = zeros(n, 1); U = y;
for k = 1:n
    y(k) = P.C*x;
    if mod(k - 1, every) == 0
        e = r - y(k);
        D = (Tf*D - Kd*(y(k) - yold)) / (Tf + Ts);      % derivative of the measurement, backward Euler
        yold = y(k);
        v = Kp*e + I + Ki*Ts*e + D;
        u = min(max(v, -umax), umax);
        if v == u || (v - u)*e < 0, I = I + Ki*Ts*e; end % the integral stops while the limit is hit
    end
    U(k) = u;
    x = P.A*x + P.B*u;
end
[R.ey, R.py] = max_error(T.y, y); [R.eu, R.pu] = max_error(T.u, U);
R.t = T.t; R.y = y; R.u = U; R.y_kl = T.y; R.u_kl = T.u;
fprintf('position: %.2e m (%.3f %%), force: %.2e N (%.3f %%)\n', R.ey, R.py, R.eu, R.pu);
end
