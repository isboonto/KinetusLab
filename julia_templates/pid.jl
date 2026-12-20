# PID on one measured output, in Julia. Edit the gains and press ▶ Run again.
# Defined for you: m (the app's model), model_path; using KinetusLab, LinearAlgebra, ControlSystemsBase.

println("sensors: ", sensor_names(m), "   joints: ", joint_names(m), "   actuators: ", actuator_names(m))

# what the controller measures: here the first sensor, or the first joint's position
out = isempty(sensor_names(m)) ? "qpos:" * joint_names(m)[1] : sensor_names(m)[1]
plant = Plant(m; inputs = [1], outputs = [out])

# Ts = the sampling time set in the app (above the block diagram)
# the set-point: `reference` is the reference r(t) chosen in the app's block diagram
# (or write your own, e.g.  r(t) = t < 0.5 ? 0.0 : 0.1)
controller = PID(kp = 100.0, ki = 150.0, kd = 8.0, N = 100, r = reference, Ts = Ts)
# (for the cart-pole / Furuta angle the plant gain is negative: use negative gains and r = 0)

println("controlling '", input_labels(plant)[1], "' from '", out, "'")
