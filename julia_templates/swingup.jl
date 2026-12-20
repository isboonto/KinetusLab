# Furuta pendulum: swing up from hanging by energy pumping, then catch and balance with LQR.
# Select the built-in "Furuta pendulum" system first. (Defined for you: m, model_path.)

plant = Plant(m; outputs = :state)            # y = [φ, θ, φ̇, θ̇], θ = 0 upright
lin = linearize(plant)
K = lqr(ss(lin), Diagonal([1.0, 10.0, 0.1, 0.1]), fill(1.0, 1, 1))

# pendulum mass and centre-of-mass distance, read from the model
b = findfirst(==("pendulum"), body_names(m))
b === nothing && error("this template needs the built-in Furuta pendulum (a body named 'pendulum')")
mp = KinetusLab.model_array(m, :body_mass, m.nbody)[b]
l = norm(KinetusLab.model_array(m, :body_ipos, 3m.nbody)[3b-2:3b])
g = 9.81
E(θ, θd) = mp * g * l * cos(θ) + 0.5 * mp * l^2 * θd^2      # upright at rest: E₀ = m g l
E0 = mp * g * l
wrap(a) = mod(a + π, 2π) - π

mutable struct SwingUp
    umax::Float64
    balancing::Bool
end
KinetusLab.reset_controller!(c::SwingUp) = (c.balancing = false; nothing)

function (c::SwingUp)(t, y)
    φ, θ, φd, θd = y
    θw = wrap(θ)
    abs(θw) < 0.3 && (c.balancing = true)                      # close to upright: hand over to LQR
    c.balancing && return clamp.(-K * [wrap(φ), θw, φd, θd], -c.umax, c.umax)
    s = θd * cos(θ) == 0 ? 1.0 : sign(θd * cos(θ))
    [clamp(20 * (E(θ, θd) - 1.1E0) * s - 0.03φd, -c.umax, c.umax)]   # pump energy against θ̇ cos θ
end

controller = SwingUp(0.5, false)              # torque limit 0.5 N·m
# Ts = the sampling time set in the app (above the block diagram)
qpos0 = [0.0, π - 0.05]                       # hanging, slightly off centre
println("m = $mp kg, l = $l m;  LQR K = ", round.(K, digits = 3))
