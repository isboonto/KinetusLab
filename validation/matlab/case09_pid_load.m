function R = case09_pid_load
%CASE09  PID (N = 50) on 1/(s(s+2)): a setpoint step at 0.5 s and a load of -2 at 6 s.
s = tf('s'); G = 1/(s*(s + 2)); C = pid(10, 4, 3, 1/50);
yr = minreal(feedback(C*G, 1)); yd = minreal(feedback(G, C)); ur = minreal(feedback(C, G)); ud = -minreal(feedback(C*G, 1));
R.sweep = sweep('pid_load', {'implicitfast'}, {'y', 'u'}, ...
    @(t) [shifted(yr, t, 0.5) - 2*shifted(yd, t, 6), shifted(ur, t, 0.5) - 2*shifted(ud, t, 6)]);
end
