function [X, tolerance] = ref_ode(f, t, x0, breaks)
%REF_ODE  Reference solution of x' = f(t,x) at the times t. The input may jump at the times in `breaks`:
% the integration restarts there. `tolerance` is the largest difference between two different solvers
% (ode89 and ode113), an estimate of the error of the reference itself.
if nargin < 4, breaks = []; end
X = run_with(@ode89, 1e-12); Y = run_with(@ode113, 1e-12);
tolerance = max(abs(X - Y));
    function X = run_with(solver, tol)
        o = odeset('RelTol', tol, 'AbsTol', 1e-13);
        X = zeros(numel(t), numel(x0)); x = x0(:);
        edges = [t(1), breaks(:)', t(end)];
        for k = 1:numel(edges) - 1
            a = edges(k); b = edges(k+1);
            mid = (a + b) / 2;                             % which side of a jump f must see
            in = find(t >= a - 1e-12 & t <= b + 1e-12);
            ts = unique([a; t(in); b]);
            keep = [true; diff(ts) > 1e-10]; ts = ts(keep);
            if numel(ts) == 2, ts = [ts(1); mean(ts); ts(2)]; end
            [~, Z] = solver(@(tt, xx) f(min(max(tt, a + 1e-12*(mid>a)), b - 1e-12), xx), ts, x, o);
            [~, loc] = min(abs(ts' - t(in)), [], 2);
            X(in, :) = Z(loc, :);
            x = Z(end, :)';
        end
    end
end
