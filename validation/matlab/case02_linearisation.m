function R = case02_linearisation
%CASE02  A and B of the built-in systems against the exact Jacobian of the equations of motion.
g = 9.81; e = 1e-6;                                      % e: the tiny inertia the app gives a point mass
two = @(x, u) [x(3); x(4); (-60*x(1) + 20*x(2) - 0.7*x(3) + 0.2*x(4))/1; (20*x(1) - 20*x(2) + 0.2*x(3) - 0.2*x(4) + u)/0.5];
dcm = @(x, u) [x(2); (0.05*(x(3) - 0.05*x(2))/1 - 0.02*x(2))/0.01; (u - x(3))/0.05];
pen = struct('m', 1, 'l', 1, 'I', e, 'b', 0.5, 'g', g);
cp  = struct('M', 1, 'm', 0.2, 'l', 0.6, 'I', e, 'b', 0.1, 'g', g);
fu  = struct('J', 0.01, 'r', 0.3, 'm', 0.1, 'l', 0.3, 'I', e, 'Iz', e, 'b', 0.01, 'c', 0.0005, 'g', g);
C = {'msd',           'Mass-spring-damper',      @(x,u) [x(2); -20*x(1) - 2*x(2) + u], [0;0]
     'two_mass',      'Two masses',              two,                                 [0;0;0;0]
     'dc_motor',      'DC motor',                dcm,                                 [0;0;0]
     'pendulum_down', 'Pendulum, hanging',       @(x,u) pendulum_rhs(x, u, pen),      [0;0]
     'cartpole_up',   'Cart-pole, upright',      @(x,u) cartpole_rhs(x, u, cp),       [0;0;0;0]
     'cartpole_down', 'Cart-pole, hanging',      @(x,u) cartpole_rhs(x, u, cp),       [0;pi;0;0]
     'furuta_up',     'Rotary pendulum, upright', @(x,u) furuta_rhs(x, u, fu),        [0;0;0;0]};
R = struct('name', {}, 'eA', {}, 'eB', {}, 'pole', {}, 'pole_kl', {});
here = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
for i = 1:size(C, 1)
    f = C{i,3}; x0 = C{i,4};
    A = jac(@(x) f(x, 0), x0);  B = jac(@(u) f(x0, u), 0);
    Ak = readmatrix(fullfile(here, ['lin_' C{i,1} '_A.csv']));  Bk = readmatrix(fullfile(here, ['lin_' C{i,1} '_B.csv']));
    [~, a] = max(real(eig(A)));  p = eig(A);  [~, b] = max(real(eig(Ak)));  q = eig(Ak);
    R(i) = struct('name', C{i,2}, 'eA', max(abs(Ak - A), [], 'all')/max(abs(A), [], 'all'), ...
                  'eB', max(abs(Bk - B), [], 'all')/max(abs(B), [], 'all'), 'pole', real(p(a)), 'pole_kl', real(q(b)));
    fprintf('%-26s rel. error A %.1e  B %.1e   rightmost pole %9.5f / %9.5f\n', C{i,2}, R(i).eA, R(i).eB, R(i).pole, R(i).pole_kl);
end
end
