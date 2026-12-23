function R = derive_equations
%DERIVE_EQUATIONS  Derives the equations of motion from the energies (Lagrange) and checks the *_rhs functions
% against them at random states. Needs the Symbolic Math Toolbox.
rng(1);
v = num2cell(sym({'q1' 'q2' 'v1' 'v2' 'a1' 'a2' 'u'}, 'real')); [q1, q2, v1, v2, a1, a2, u] = v{:};
R = struct('name', {}, 'error', {});
% pendulum
p = struct('m', 0.7, 'l', 0.4, 'I', 0.03, 'b', 0.05, 'g', 9.81);
T = (p.I + p.m*p.l^2)*v1^2/2;  V = -p.m*p.g*p.l*cos(q1);
R(end+1) = check('Pendulum', T, V, u - p.b*v1, 1, @(x, uu) pendulum_rhs(x, uu, p));
% cart and pole
p = struct('M', 1.3, 'm', 0.4, 'l', 0.5, 'I', 0.02, 'b', 0.3, 'g', 9.81);
pos = [q1 + p.l*sin(q2); p.l*cos(q2)];  vel = jacobian(pos, [q1 q2])*[v1; v2];
T = p.M*v1^2/2 + p.m*(vel.'*vel)/2 + p.I*v2^2/2;  V = p.m*p.g*pos(2);
R(end+1) = check('Cart and pole', T, V, [u - p.b*v1; 0], 2, @(x, uu) cartpole_rhs(x, uu, p));
% rotary pendulum: position of the rod's centre, and its angular velocity in the rod's own axes
p = struct('J', 0.02, 'm', 0.3, 'r', 0.25, 'l', 0.2, 'I', 0.004, 'Iz', 0.0007, 'b', 0.02, 'c', 0.003, 'g', 9.81);
Rz = [cos(q1) -sin(q1) 0; sin(q1) cos(q1) 0; 0 0 1];
Rx = [1 0 0; 0 cos(q2) sin(q2); 0 -sin(q2) cos(q2)];          % turn by q2 about -x
pos = Rz*[p.r; 0; 0] + Rz*Rx*[0; 0; p.l];  vel = jacobian(pos, [q1 q2])*[v1; v2];
w = Rx.'*[0; 0; v1] + [-v2; 0; 0];
T = p.J*v1^2/2 + p.m*(vel.'*vel)/2 + w.'*diag([p.I p.I p.Iz])*w/2;  V = p.m*p.g*pos(3);
R(end+1) = check('Rotary pendulum', T, V, [u - p.b*v1; -p.c*v2], 2, @(x, uu) furuta_rhs(x, uu, p));
for k = 1:numel(R), fprintf('%-16s largest difference from Lagrange: %.1e\n', R(k).name, R(k).error); end

    function r = check(name, T, V, Q, n, rhs)
        q = [q1; q2]; v = [v1; v2]; a = [a1; a2]; q = q(1:n); v = v(1:n); a = a(1:n);
        L = T - V;
        dLv = jacobian(L, v).';
        eqn = jacobian(dLv, q)*v + jacobian(dLv, v)*a - jacobian(L, q).' - Q;
        f = matlabFunction(eqn, 'Vars', {q, v, a, u});
        e = 0;
        for i = 1:200
            x = 6*rand(2*n, 1) - 3; uu = 4*rand - 2;
            dx = rhs(x, uu);
            e = max(e, max(abs(f(x(1:n), x(n+1:end), dx(n+1:end), uu))));   % the residual must be zero
        end
        r = struct('name', name, 'error', e);
    end
end
