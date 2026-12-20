# Your own controller. Defined for you: m (the app's model), model_path;
# using KinetusLab, LinearAlgebra, ControlSystemsBase. The script must define `controller`.

plant = Plant(m)                              # inputs: all actuators; outputs: the sensors
println("inputs:  ", input_labels(plant))
println("outputs: ", output_labels(plant))

# Ts: how often controller(t, y) is called [s] — the sampling time set in the app, above the block diagram
nu = length(input_labels(plant))

# any function of time t and the measurements y (a vector, ordered as the outputs above)
# that returns one value per input. `reference()` is the reference r(t) set in the app's
# block diagram (the app adds the diagram's disturbances itself)
controller = function (t, y)
    fill(0.2 * sin(2π * 0.5 * t), nu)
end

# optional: the initial state of the run (full qpos / qvel vectors)
# qpos0 = zeros(m.nq)
