function R = case08_motor_speed_loop
%CASE08  PI speed control of a DC motor: circuit (R, L), rotor and controller drawn as blocks.
Ra = 1; La = 0.5; K = 0.01; J = 0.01; b = 0.1; s = tf('s');
C = 100 + 200/s;
P = ss([-Ra/La -K/La; K/J -b/J], [1/La; 0], [0 1; 1 0], 0);  % states i, w; outputs w, i
T = feedback(P*C, 1, 1, 1);                                % feedback of w only
R.sweep = sweep('dcmotor_pi', {'implicitfast', 'rk4'}, {'w', 'i'}, @(t) shifted(T, t, 0.5));
end
