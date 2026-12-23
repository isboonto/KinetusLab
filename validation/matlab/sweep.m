function S = sweep(name, integrators, signals, reference)
%SWEEP  Errors of a drawn model for every time step and integrator. reference(t) gives one column per signal.
us = [4000 2000 1000 500 250];
S = struct('name', name, 'h', us*1e-6, 'integrators', {integrators}, 'err', zeros(numel(integrators), 5, numel(signals)), ...
           'pct', zeros(numel(integrators), 5, numel(signals)));
T = load_kl(sprintf('%s_%s_1000us', name, integrators{end}));
S.t = T.t; S.ref = reference(T.t); S.kl = T{:, signals};
T = load_kl(sprintf('%s_implicitfast_1000us', name)); S.kl_default = T{:, signals};
for i = 1:numel(integrators)
    for k = 1:5
        T = load_kl(sprintf('%s_%s_%dus', name, integrators{i}, us(k)));
        assert(max(abs(T.t - S.t)) < 1e-9)
        for j = 1:numel(signals)
            [S.err(i,k,j), S.pct(i,k,j)] = max_error(T.(signals{j}), S.ref(:,j));
        end
    end
end
for j = 1:numel(signals)
    for i = 1:numel(integrators)
        fprintf('%-13s %-13s %-12s max error at h = 4, 2, 1, 0.5, 0.25 ms: %s\n', name, signals{j}, integrators{i}, sprintf('%9.1e', S.err(i,:,j)));
    end
end
end
