function R = case06_nonlinear_motion
%CASE06  Large nonlinear motions of drawn mechanisms against ode89/ode113.
g = 9.81; both = {'implicitfast', 'rk4'};
% pendulum: rod 0.2 kg, 0.6 m, released at 120 deg, no friction
p = struct('m', 0.2, 'l', 0.3, 'I', 0.006, 'b', 0, 'g', g); tol = [];
R.pendulum = sweep('pendulum', both, {'theta', 'omega'}, @(t) ode(@(~, x) pendulum_rhs(x, 0, p), t, [deg2rad(120); 0]));
% its exact period from the elliptic integral, and the energy
w0 = sqrt(p.m*g*p.l/(p.I + p.m*p.l^2));
R.period = 4*ellipke(sin(deg2rad(60))^2)/w0;
E = @(T) (p.I + p.m*p.l^2)*T.omega.^2/2 + p.m*g*p.l*(1 - cos(T.theta));
for i = 1:2
    T = load_kl(['pendulum_' both{i} '_1000us']);
    R.period_kl(i) = period(T.t, T.theta, T.omega);
    e = E(T); R.energy(i) = max(abs(e - e(1)))/e(1);
end
fprintf('period: exact %.8f s, KinetusLab %.8f (implicitfast) %.8f (RK4); energy drift %.1e, %.1e\n', R.period, R.period_kl, R.energy);
% cart and pole, 30 deg from upright, no force
p = struct('M', 1, 'm', 0.2, 'l', 0.3, 'I', 0.006, 'b', 0.1, 'g', g);
R.cartpole = sweep('cartpole', both, {'x', 'theta'}, @(t) ode(@(~, x) cartpole_rhs(x, 0, p), t, [0; deg2rad(30); 0; 0]));
% rotary pendulum: arm turning at 180 deg/s, rod 60 deg from upright
p = struct('J', 0.004, 'r', 0.2, 'm', 0.1, 'l', 0.15, 'I', 0.00075, 'Iz', 2e-6, 'b', 0.002, 'c', 0.0002, 'g', g);
R.rotary = sweep('rotary', both, {'phi', 'theta'}, @(t) ode(@(~, x) furuta_rhs(x, 0, p), t, [0; deg2rad(60); pi; 0]));
% The same with the smallest masses MuJoCo allows: a joint without a body of its own gets 1e-7 kg and
% 1e-10 kg m^2 in KinetusLab, because MuJoCo refuses a massless moving part. This explains the constant
% difference that is left with RK4. (MuJoCo puts the mass of a joint that has an offset r at 2r.)
fprintf('-- reference with the 1e-7 kg of each bare joint\n'); dm = 1e-7; dI = 1e-10;
p = struct('m', 0.2, 'l', 0.3, 'I', 0.006 + dI, 'b', 0, 'g', g);
R.pendulum_m = sweep('pendulum', both, {'theta', 'omega'}, @(t) ode(@(~, x) pendulum_rhs(x, 0, p), t, [deg2rad(120); 0]));
p = struct('M', 1 + 2*dm, 'm', 0.2, 'l', 0.3, 'I', 0.006 + dI, 'b', 0.1, 'g', g);
R.cartpole_m = sweep('cartpole', both, {'x', 'theta'}, @(t) ode(@(~, x) cartpole_rhs(x, 0, p), t, [0; deg2rad(30); 0; 0]));
p = struct('J', 0.004 + dI + dm*(2*0.2)^2, 'r', 0.2, 'm', 0.1, 'l', 0.15, 'I', 0.00075 + dI, 'Iz', 2e-6 + dI, 'b', 0.002, 'c', 0.0002, 'g', g);
R.rotary_m = sweep('rotary', both, {'phi', 'theta'}, @(t) ode(@(~, x) furuta_rhs(x, 0, p), t, [0; deg2rad(60); pi; 0]));
R.tolerance = max(tol);
fprintf('the two reference solvers agree within %.1e\n', R.tolerance);
    function Y = ode(f, t, x0)
        [X, d] = ref_ode(f, t, x0); tol = [tol max(d)];
        if numel(x0) == 2, Y = X; else, Y = X(:, 1:2); end
    end
end
function P = period(t, q, w)
% upward zero crossings by cubic (Hermite) interpolation
k = find(q(1:end-1) < 0 & q(2:end) >= 0); z = zeros(size(k));
for i = 1:numel(k)
    a = k(i); H = t(a+1) - t(a);
    f = @(s) (2*s^3-3*s^2+1)*q(a) + (s^3-2*s^2+s)*H*w(a) + (-2*s^3+3*s^2)*q(a+1) + (s^3-s^2)*H*w(a+1);
    z(i) = t(a) + H*fzero(f, [0 1]);
end
P = (z(end) - z(1))/(numel(z) - 1);
end
