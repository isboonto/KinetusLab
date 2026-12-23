function y = shifted(sys, t, t0)
%SHIFTED  Step response of sys to a unit step at t0, at the times t (evenly spaced, t0 on the grid).
k = find(t >= t0 - 1e-9); y = zeros(numel(t), size(sys, 1));
y(k, :) = step(sys, t(1:numel(k)));
end
