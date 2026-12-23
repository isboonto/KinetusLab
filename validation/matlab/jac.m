function J = jac(f, x)
%JAC  Exact Jacobian of f at x (complex step: no subtraction, so no rounding error).
n = numel(x); J = zeros(numel(f(x)), n);
for k = 1:n
    z = complex(x); z(k) = z(k) + 1e-30i;
    J(:, k) = imag(f(z)) / 1e-30;
end
end
