function R = case07_lqr_cartpole
%CASE07  The LQR cart-pole template: the gains against lqr(), then the nonlinear closed loop.
m = 0.2; rad = 0.015; len = 0.6;
p = struct('M', 1, 'm', m, 'l', 0.3, 'I', m*(3*rad^2 + len^2)/12, 'b', 0.1, 'g', 9.81);
A = jac(@(x) cartpole_rhs(x, 0, p), zeros(4, 1)); B = jac(@(u) cartpole_rhs(zeros(4, 1), u, p), 0);
K = lqr(A, B, diag([10 50 1 1]), 0.1); N = -1/([1 0 0 0]*((A - B*K)\B));
R.K = [K N]; R.K_kl = [kl_value('lqr_k1') kl_value('lqr_k2') kl_value('lqr_k3') kl_value('lqr_k4') kl_value('lqr_n')];
fprintf('gains MATLAB     %s\n      KinetusLab %s\n', sprintf('%10.4f', R.K), sprintf('%10.4f', R.K_kl));
k = R.K_kl(1:4); n = R.K_kl(5);                          % the loop uses the app's gains (3 decimals)
f = @(t, x) cartpole_rhs(x, min(max(n*0.5*(t >= 1) - k*x, -30), 30), p);
R.sweep = sweep('cartpole_lqr', {'implicitfast', 'rk4'}, {'x', 'theta'}, @ref);
% the same loop with the force held over each step of 1 ms, as KinetusLab does it
T = load_kl('cartpole_lqr_rk4_1000us'); h = 1e-3; x = [0; deg2rad(5); 0; 0]; Y = zeros(height(T), 2);
for j = 0:4*(height(T) - 1)
    if mod(j, 4) == 0, Y(j/4 + 1, :) = x(1:2)'; end
    F = min(max(n*0.5*(j >= 1000) - k*x, -30), 30); g_ = @(x) cartpole_rhs(x, F, p); d = h/4;
    for q = 1:4                                          % four Runge-Kutta steps inside each hold
        k1 = g_(x); k2 = g_(x + d/2*k1); k3 = g_(x + d/2*k2); k4 = g_(x + d*k3); x = x + d/6*(k1 + 2*k2 + 2*k3 + k4);
    end
end
R.held = max(abs(T{:, {'x', 'theta'}} - Y));
fprintf('force held over 1 ms in MATLAB too: max error with RK4 %.1e m, %.1e rad\n', R.held);
    function Y = ref(t)
        [X, d] = ref_ode(f, t, [0; deg2rad(5); 0; 0], 1); Y = X(:, 1:2); R.tolerance = max(d);
    end
end
