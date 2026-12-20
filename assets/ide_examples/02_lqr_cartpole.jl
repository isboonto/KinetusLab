# 02 · LQR on the cart-pole: design on the linearised MuJoCo model, test on the nonlinear one,
# and watch it in KinetusLab (start the app first: toolbar KinetusLab).

## Load the cart-pole and show it in the app
using KinetusLab, ControlSystemsBase, LinearAlgebra
lab = connect_lab()
m = load_model(joinpath(pkgdir(KinetusLab), "models", "cartpole.xml"))
show_model!(lab, m)                # every page of the app now runs the cart-pole

## Linearise and design
p = Plant(m; outputs = :state)     # y = full state [x, θ, ẋ, θ̇]
lin = linearize(p)
sys = ss(lin)
Q = Diagonal([10.0, 100.0, 1.0, 1.0]); R = fill(0.1, 1, 1)
K = lqr(sys, Q, R)
println("K = ", round.(K, digits = 2))
println("closed-loop poles: ", round.(eigvals(lin.A - lin.B * K), digits = 3))

## Run it live: start tilted, move the cart to x = 0.5 m after 1 s
ctrl = StateFeedback(K; x_ref = t -> [t < 1 ? 0.0 : 0.5, 0, 0, 0])
r = animate!(lab, p, ctrl; T = 6, Ts = 0.01, qpos = [0.0, 0.2])
println("final x = ", round(r["x"][end], digits = 3), " m,  max |F| = ", round(maximum(abs, r["force"]), digits = 1), " N")
