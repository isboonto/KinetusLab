function R = case11_constraints
%CASE11  What MuJoCo solves as soft constraints: Coulomb friction and a closed mechanism.
% a 1 kg block at 1 m/s against 2 N: x = t - t^2 until 0.5 s, then 0.25 m
R.friction = sweep('friction', {'implicitfast', 'rk4'}, {'x'}, @(t) (t - t.^2).*(t < 0.5) + 0.25*(t >= 0.5));
% slider-crank: the piston must be where the crank angle of the same instant puts it (r = 0.1 m, l = 0.3 m)
us = [4000 2000 1000 500 250]; in = {'implicitfast', 'rk4'};
for i = 1:2
    for k = 1:5
        T = load_kl(sprintf('slider_crank_%s_%dus', in{i}, us(k)));
        R.crank(i, k) = max(abs(T.p - (0.1*cos(T.theta) + sqrt(0.3^2 - 0.1^2*sin(T.theta).^2))));
    end
    fprintf('slider-crank  %-13s largest gap [m] at h = 4 ... 0.25 ms: %s\n', in{i}, sprintf('%9.1e', R.crank(i, :)));
end
end
