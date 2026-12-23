function R = case10_windup
%CASE10  Integrator windup: PI (3, 1.5) on 1/(4s+1), |u| <= 1.2, without and with anti-windup, step at 1 s.
% The switching makes a variable-step solver awkward, so the reference repeats the law with a step of 10 us;
% the plant is integrated exactly.
R.sweep = sweep('windup', {'implicitfast'}, {'y_windup', 'y_antiwindup'}, @ref);
[~, R.tolerance] = ref(R.sweep.t);
    function [Y, d] = ref(t)
        Y = law(t, 1e-5); if nargout > 1, d = max(abs(Y - law(t, 2e-5)), [], 'all'); end
    end
    function Y = law(t, h)
        skip = round((t(2) - t(1))/h); n = (numel(t) - 1)*skip; a = exp(-h/4);
        y = [0 0]; I = [0 0]; Y = zeros(numel(t), 2); k1 = round(1/h);
        for k = 0:n
            if mod(k, skip) == 0, Y(k/skip + 1, :) = y; end
            r = double(k >= k1);
            e1 = r - y(1); v1 = 3*e1 + 1.5*I(1); I(1) = I(1) + h*e1;
            e2 = r - y(2); v2 = 3*e2 + 1.5*I(2);
            if ~((v2 > 1.2 && e2 > 0) || (v2 < -1.2 && e2 < 0)), I(2) = I(2) + h*e2; end
            y(1) = a*y(1) + (1 - a)*min(max(v1, -1.2), 1.2);
            y(2) = a*y(2) + (1 - a)*min(max(v2, -1.2), 1.2);
        end
    end
end
