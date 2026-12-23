function dx = furuta_rhs(x, tau, p)
%FURUTA_RHS  Rotary pendulum: arm (inertia J about its axis, length r, friction b), pendulum (mass m,
% centre at l, inertia I about its centre across the rod and Iz along it, friction c).
% x = [arm angle; pendulum angle; arm rate; pendulum rate], pendulum angle 0 = upright.
s = sin(x(2)); c = cos(x(2));
D  = p.m*p.l^2 + p.I - p.Iz;
Mq = [p.J + p.m*p.r^2 + (p.m*p.l^2 + p.I)*s^2 + p.Iz*c^2, p.m*p.r*p.l*c; p.m*p.r*p.l*c, p.m*p.l^2 + p.I];
h  = [tau - p.b*x(3) + p.m*p.r*p.l*s*x(4)^2 - 2*D*s*c*x(3)*x(4); -p.c*x(4) + D*s*c*x(3)^2 + p.m*p.g*p.l*s];
dx = [x(3); x(4); Mq \ h];
end
