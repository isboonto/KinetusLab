# 01 · PID on the model KinetusLab shows, run live in the app's 3-D view.
# Start KinetusLab first (toolbar: KinetusLab). F5 runs the whole file; Ctrl+Enter runs the
# section (between ## lines) the cursor is in, so you can change a gain and run only that part.

## Connect to the app and take its model
using KinetusLab
lab = connect_lab()
m = lab_model(lab)                 # the model every page of the app runs
p = Plant(m)
println("inputs: ", input_labels(p), "   outputs: ", output_labels(p))

## Tune the PID and run it (watch the app)
Ts = 0.001                         # controller sampling time [s]
step = t -> t >= 0.5 ? 0.1 : 0.0   # reference: step 0.1 at t = 0.5 s
pid = PID(kp = 100, ki = 150, kd = 8, r = step, Ts = Ts)
r = animate!(lab, p, pid; T = 5, Ts = Ts)

## Look at the result here
y = r.y[:, 1]
println("final value  y(end) = ", round(y[end], digits = 4))
println("overshoot    ", round(100 * (maximum(y) - y[end]) / abs(y[end]), digits = 1), " %")
