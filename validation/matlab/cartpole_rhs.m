function dx = cartpole_rhs(x, F, p)
%CARTPOLE_RHS  Cart (mass M, friction b) and pole (mass m, centre at l, inertia I about its centre).
% x = [cart position; pole angle; cart speed; pole rate], angle 0 = upright.
s = sin(x(2)); c = cos(x(2));
Mq = [p.M + p.m, p.m*p.l*c; p.m*p.l*c, p.I + p.m*p.l^2];
h  = [F - p.b*x(3) + p.m*p.l*s*x(4)^2; p.m*p.g*p.l*s];
dx = [x(3); x(4); Mq \ h];
end
