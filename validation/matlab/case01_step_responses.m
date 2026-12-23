function R = case01_step_responses
%CASE01  Step responses of three linear built-in systems, and their step metrics. h = 1 ms.
s = tf('s');
m = 1; k = 20; c = 2;                                   % mass-spring-damper, 5 N
S(1) = item('msd', 'Mass-spring-damper', 'x [m]', 5/(m*s^2 + c*s + k));
J = 0.01; b = 0.02; Ra = 1; K = 0.05; te = 0.05;        % DC motor with a lag on the voltage, 10 V
S(2) = item('dc_motor', 'DC motor', '\omega [rad/s]', 10*(K/Ra)/((te*s + 1)*(J*s + b + K^2/Ra)));
m1 = 1; m2 = 0.5; k1 = 40; k2 = 20; c1 = 0.5; c2 = 0.2; % two masses, 5 N on the second, its position
A = [0 0 1 0; 0 0 0 1; -(k1+k2)/m1 k2/m1 -(c1+c2)/m1 c2/m1; k2/m2 -k2/m2 c2/m2 -c2/m2];
S(3) = item('two_mass', 'Two masses', 'x_2 [m]', ss(A, [0;0;0;5/m2], [0 1 0 0], 0));
for i = 1:3
    T = load_kl(['step_' S(i).key]);
    ref = step(S(i).sys, T.t);
    [S(i).err, S(i).pct] = max_error(T.y, ref);
    S(i).t = T.t; S(i).kl = T.y; S(i).ref = ref;
    % stepinfo on a fine grid: on its own default grid the overshoot is up to 0.13 points too low
    tf_ = 40*(i == 3) + 10*(i < 3); [y, t] = step(S(i).sys, 0:1e-4:tf_);
    I = stepinfo(y, t, dcgain(S(i).sys));
    S(i).metrics = [I.RiseTime kl_value([S(i).key '_rise']); I.SettlingTime kl_value([S(i).key '_settling']); ...
                    I.Overshoot kl_value([S(i).key '_overshoot'])];
    fprintf('%-20s max error %.2e (%.3f %%)\n', S(i).name, S(i).err, S(i).pct);
    fprintf('    rise, settling, overshoot   MATLAB %8.4f %8.4f %8.4f   KinetusLab %8.4f %8.4f %8.4f\n', S(i).metrics(:,1), S(i).metrics(:,2));
end
R = S;
    function r = item(key, name, unit, sys)
        r = struct('key', key, 'name', name, 'unit', unit, 'sys', ss(sys), 'err', [], 'pct', [], 't', [], 'kl', [], 'ref', [], 'metrics', []);
    end
end
