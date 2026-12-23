function dx = pendulum_rhs(x, tau, p)
%PENDULUM_RHS  (I + m l^2) th'' + b th' + m g l sin(th) = tau,   x = [th; th'], th = 0 hanging.
dx = [x(2); (tau - p.b*x(2) - p.m*p.g*p.l*sin(x(1))) / (p.I + p.m*p.l^2)];
end
