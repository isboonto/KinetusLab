# LQR state feedback, designed in Julia on the app's current model.
# Defined for you: m (the app's model), model_path; using KinetusLab, LinearAlgebra, ControlSystemsBase.
# Works for any model with an actuator and no free/ball joints. Press ▶ Run in Julia.

plant = Plant(m; outputs = :state)            # y = full state [q; q̇]
lin = linearize(plant)                        # about qpos0 (θ = 0 is upright for the pendulums)
sys = ss(lin)

nq = m.nq
Q = Diagonal([fill(10.0, nq); fill(1.0, m.nv); fill(1.0, m.na)])   # positions, velocities, actuator states
R = Diagonal(fill(0.1, length(input_labels(plant))))
K = lqr(sys, Q, R)

# track the block diagram's reference r(t) with the first state (e.g. the cart position):
# the steady state (xs, us) that holds the first state at 1, solved from 0 = A xs + B us,
# scaled by r — the feed-forward us removes the steady-state error
n, nu = size(lin.B)
sol = pinv([lin.A lin.B; [1.0 zeros(1, n + nu - 1)]]) * [zeros(n); 1.0]
xs, us = sol[1:n], sol[n+1:end]
controller = StateFeedback(K; x_ref = t -> lin.x_op .+ reference() .* xs, u_ff = t -> reference() .* us)
# it runs every Ts s (zero-order hold): Ts is the sampling time set in the app, above the block diagram

# start with a pendulum tilted 0.1 rad when there is one
qpos0 = copy(lin.x_op[1:nq])
k = findfirst(==("theta"), joint_names(m))
k === nothing || (qpos0[k] += 0.1)

println("state:  ", state_labels(m))
println("K = ", round.(K, sigdigits = 4))
println("open-loop poles:   ", round.(poles(lin), sigdigits = 4))
println("closed-loop poles: ", round.(eigvals(lin.A - lin.B * K), sigdigits = 4))
