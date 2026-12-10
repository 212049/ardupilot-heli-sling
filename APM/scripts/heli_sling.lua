-- Single-main-rotor ArduHeli, H7 build with Lua, tested API target Copter-4.7.
-- Standalone SD-card applet. See README_zh.md for calibration and RC switch setup.
local mass = (function()
-- Estimate a suspended payload's mass from steady-hover collective at a measured head speed.
-- A calibration consists of two hover measurements at the same reference RPM:
-- empty hook (with sling attached) and one known positive payload mass.

local mass = {}
local Estimator = {}
Estimator.__index = Estimator

local DEFAULT_STABLE_SECONDS = 3.0
local MAX_SAMPLE_INTERVAL_SECONDS = 0.5
local MIN_CALIBRATION_SPAN = 0.01

local function is_finite(value)
    return type(value) == "number" and value > -math.huge and value < math.huge
end

local function positive_or(value, default)
    if is_finite(value) and value > 0 then
        return value
    end
    return default
end

local function reset_window(self)
    self.window_seconds = 0
    self.window_collective = 0
    self.window_rpm = 0
    self.collective_min = math.huge
    self.collective_max = -math.huge
    self.rpm_min = math.huge
    self.rpm_max = -math.huge
end

function Estimator:reset()
    reset_window(self)
    self.collective_mean = nil
    self.rpm_mean = nil
end

function mass.new()
    local self = setmetatable({}, Estimator)
    self:reset()
    return self
end

function mass.sample_inputs(rpm_instance)
    -- On TradHeli the filtered motor-library throttle field is the collective
    -- command passed to the swash mixer. It is separate from the RSC output.
    local collective = motors and motors:get_throttle() or nil
    local rpm = RPM and RPM:get_rpm(rpm_instance or 0) or nil
    return collective, rpm
end

local function valid_row(empty, loaded)
    return is_finite(empty) and is_finite(loaded) and empty > 0 and loaded <= 1
        and loaded - empty >= MIN_CALIBRATION_SPAN
end

local function rpm_allowed(rpm, config, reference, tolerance)
    if not reference then return true end
    local upper = config.rpm_reference2 or 0
    if upper ~= 0 then
        return is_finite(upper) and upper > reference
            and rpm >= reference - 0.01 and rpm <= upper + 0.01
    end
    return math.abs(rpm - reference) <= reference * tolerance
end

local function estimate_payload(collective, rpm, config, rpm_reference, rpm_tolerance)
    if rpm_reference == nil then
        return nil, "rpm_reference_required"
    end
    if not rpm_allowed(rpm, config, rpm_reference, rpm_tolerance) then
        return nil, "rpm_out_of_band"
    end

    local empty = config.empty_collective
    local loaded = config.loaded_collective
    local known_mass = config.known_mass_kg
    if not valid_row(empty, loaded) or not is_finite(known_mass) or known_mass <= 0 then
        return nil, "uncalibrated"
    end
    if (config.rpm_reference2 or 0) ~= 0 then
        if not valid_row(config.empty_collective2, config.loaded_collective2) then
            return nil, "uncalibrated"
        end
        local t = math.min(1, math.max(0, (rpm-rpm_reference) / (config.rpm_reference2-rpm_reference)))
        empty = empty + t * (config.empty_collective2 - empty)
        loaded = loaded + t * (config.loaded_collective2 - loaded)
    end
    if collective < empty - 1e-6 then
        return nil, "below_calibration"
    end
    if collective > loaded + 1e-6 then
        return nil, "above_calibration"
    end
    return math.max(0, math.min(1, (collective - empty) / (loaded - empty))) * known_mass, "estimated"
end

function Estimator:update(snapshot, config)
    local dt = snapshot.dt_s
    local collective = snapshot.collective
    local rpm = snapshot.rpm
    if not snapshot.eligible then
        self:reset()
        return { stable = false, status = "not_eligible" }
    end
    if not is_finite(dt) or dt <= 0 or dt > MAX_SAMPLE_INTERVAL_SECONDS
        or not is_finite(collective) or collective < 0 or collective > 1
        or not is_finite(snapshot.climb_mps) or not is_finite(snapshot.horizontal_mps)
        or not is_finite(snapshot.tilt_deg) or snapshot.horizontal_mps < 0 or snapshot.tilt_deg < 0 then
        self:reset()
        return { stable = false, status = "invalid_sample" }
    end
    if not is_finite(rpm) or rpm <= 0 then
        self:reset()
        return { stable = false, status = "rpm_unavailable" }
    end
    if math.abs(snapshot.climb_mps) > positive_or(config.max_climb_mps, 0.2)
        or snapshot.horizontal_mps > positive_or(config.max_horizontal_mps, 0.35)
        or snapshot.tilt_deg > positive_or(config.max_tilt_deg, 12) then
        self:reset()
        return { stable = false, status = "not_hovering" }
    end

    local rpm_reference = positive_or(config.rpm_reference, nil)
    local rpm_tolerance = positive_or(config.rpm_tolerance, 0.03)
    if not rpm_allowed(rpm, config, rpm_reference, rpm_tolerance) then
        self:reset()
        return { stable = false, status = "rpm_out_of_band" }
    end

    local collective_span = positive_or(config.max_collective_span, 0.025)
    local rpm_span_fraction = positive_or(config.max_rpm_span_fraction, 0.03)
    local collective_min = math.min(self.collective_min, collective)
    local collective_max = math.max(self.collective_max, collective)
    local rpm_min = math.min(self.rpm_min, rpm)
    local rpm_max = math.max(self.rpm_max, rpm)
    local window_changed = collective_max - collective_min > collective_span
        or rpm_max - rpm_min > rpm_min * rpm_span_fraction
    local baseline_changed = self.collective_mean ~= nil
        and (math.abs(collective - self.collective_mean) > collective_span
            or math.abs(rpm - self.rpm_mean) > self.rpm_mean * rpm_span_fraction)
    if window_changed or baseline_changed then
        self:reset()
        collective_min, collective_max = collective, collective
        rpm_min, rpm_max = rpm, rpm
    end

    self.collective_min, self.collective_max = collective_min, collective_max
    self.rpm_min, self.rpm_max = rpm_min, rpm_max
    self.window_seconds = self.window_seconds + dt
    local fraction = dt / self.window_seconds
    self.window_collective = self.window_collective + fraction*(collective-self.window_collective)
    self.window_rpm = self.window_rpm + fraction*(rpm-self.window_rpm)

    -- Consecutive time-weighted windows avoid accumulating an entire flight's
    -- average after the payload changes. Keep the last valid means between windows.
    if self.window_seconds >= positive_or(config.stable_seconds, DEFAULT_STABLE_SECONDS) then
        self.collective_mean = self.window_collective
        self.rpm_mean = self.window_rpm
        reset_window(self)
    end
    if self.collective_mean == nil then
        return { stable = false, status = "settling" }
    end

    local payload_kg, status = estimate_payload(self.collective_mean, self.rpm_mean, config,
        rpm_reference, rpm_tolerance)
    return {
        stable = true,
        collective_mean = self.collective_mean,
        rpm_mean = self.rpm_mean,
        payload_kg = payload_kg,
        status = status,
    }
end

return mass
end)()
local damping = (function()
-- Experimental hover observer. Inputs are commanded and measured horizontal
-- accelerations in the same N/E frame, in m/s^2. There are no vehicle bindings here.
local damping = {}
local Filter = {}
Filter.__index = Filter
local function between(value, lo, hi)
    return type(value) == "number" and value >= lo and value <= hi
end

-- Preserve a closed interval when window averaging puts an endpoint a few
-- floating-point ulps outside it. The margin is relative to the calibration.
local function qualified_mass(kg, cfg)
    local eps = cfg.full_kg * 1e-6
    if between(kg, cfg.reference_kg - eps, cfg.full_kg + eps) and kg > 0 then
        return math.max(cfg.reference_kg, math.min(cfg.full_kg, kg))
    end
end

local function make_models(cfg, w)
    local models = {}
    for index, prior in ipairs({1, 0.18, 0.10}) do
        local fraction = (index - 1) * 0.5
        local tau = cfg.model_tau_s * (1 + fraction)
        local delay = cfg.model_delay_s + fraction * 0.7 * cfg.model_tau_s
        local extra = 3 * (math.atan(w*tau) - math.atan(w*cfg.model_tau_s)
            + w*(delay - cfg.model_delay_s)) + math.rad(5)
        local pn, pe = math.rad(cfg.lead_n_deg) + extra, math.rad(cfg.lead_e_deg) + extra
        models[index] = {tau=tau, delay=delay, prior=prior, score=0,
            weight=index == 1 and 1 or 0, cn=math.cos(pn), sn=math.sin(pn),
            ce=math.cos(pe), se=math.sin(pe)}
    end
    return models
end

function damping.frequency(length_m, period_s)
    if not between(length_m, 0.3, 30) then return nil end
    if period_s and period_s ~= 0 then
        if between(period_s, 0.8, 15) then return 1 / period_s end
        return nil
    end
    return math.sqrt(9.80665 / length_m) / (2 * math.pi)
end

function damping.new(config)
    local hz = damping.frequency(config.cable_length_m, config.period_s)
    if not hz then return nil, "set rope LENGTH/PERIOD" end
    if not between(config.model_gain, 0.05, 3) or not between(config.model_tau_s, 0, 0.8)
        or not between(config.model_delay_s, 0, 0.3) then return nil, "fit hover model" end
    if not between(config.feedback_gain_s, 0, 0.5)
        or not between(config.max_offset_mps, 0.01, 0.5) then return nil, "set GAIN/VMAX" end
    if config.feedback_gain_s > 0 and (not between(config.lead_n_deg, -150, 150)
        or not between(config.lead_e_deg, -150, 150)) then return nil, "set measured phase leads" end
    local mode = config.adaptive or 0
    if mode ~= 0 and mode ~= 1 and mode ~= 2 and mode ~= 3 then return nil, "set ADAPT in 0..3" end
    local min_decay = config.min_decay_frac or 0
    if mode ~= 0 and not between(min_decay, 0, 0.5) then return nil, "set DEC_MIN in 0..0.5" end
    if mode ~= 0 and config.feedback_gain_s > 0 then
        if not between(config.full_kg, 0, math.huge) or config.full_kg == math.huge
            or not between(config.reference_kg, 0, config.full_kg)
            or config.reference_kg == 0 or config.reference_kg >= config.full_kg then
            return nil, "need 0 < GREF_KG < CAL_KG"
        end
        if not between(config.heavy_gain_s, 0, config.feedback_gain_s)
            or not between(config.noise_mps2, 0, config.max_residual_mps2)
            or config.noise_mps2 == 0 then return nil, "set GHEAVY and measured NOISE" end
        if mode >= 2 and (not between(config.airframe_kg, 0, math.huge)
            or config.airframe_kg == 0 or config.airframe_kg == math.huge) then
            return nil, "set weighed MACH_KG"
        end
    end
    local n = math.rad(config.feedback_gain_s > 0 and config.lead_n_deg or 0)
    local e = math.rad(config.feedback_gain_s > 0 and config.lead_e_deg or 0)
    local self = setmetatable({ cfg = config, omega = 2 * math.pi * hz, min_decay = min_decay,
        cn = math.cos(n), sn = math.sin(n), ce = math.cos(e), se = math.sin(e) }, Filter)
    self:reset()
    return self
end

function Filter:reset()
    self.time = 0
    self.motion = nil
    self.samples = {}
    self.north = nil
    self.east = nil
    self.adapt_state, self.envelope, self.gain = 0, 0, 0
    self.kp, self.ki, self.kd = 0, 0, 0
    self.limited_n, self.limited_e = 0, 0
    self.mass_qualified = false
    self.cycle_dt, self.cycle_sum, self.poor_cycles = 0, 0, 0
    self.last_mean, self.backoff = nil, 1
    self.trip_envelope, self.trip_backoff = nil, nil
    self.activity, self.model_time, self.recent_peak = 0, 0, 0
    self.episode_s, self.quiet_s = 0, 0
    self.last_n, self.last_e = 0, 0
    if (self.cfg.adaptive or 0) >= 2 and self.cfg.feedback_gain_s > 0 then
        self.models = make_models(self.cfg, math.sqrt(9.80665 / self.cfg.cable_length_m))
    end
end

local function axis(command, accel, gain)
    return { predicted = command, band = 0, low = accel - gain * command, quad_lp = 0,
        integral = 0, derivative_lp = 0 }
end

-- Trapezoidal state-variable bandpass, Q=1. The startup DC residual is
-- preloaded into the low-pass state. Peak response is unity at the rope frequency.
local function observe(state, command, accel, alpha, gain, g, scale)
    state.predicted = state.predicted + alpha * (command - state.predicted)
    local residual = accel - gain * state.predicted
    local band = scale * (state.band + g * (residual - state.low))
    state.band = 2 * band - state.band
    state.low = state.low + 2 * g * band
    -- First-order allpass of the band output: (s-w)/(s+w) leads it by 90 deg
    -- at the identified frequency. It does not differentiate the raw IMU.
    local v = g / (1 + g) * (band - state.quad_lp)
    local quad_low = state.quad_lp + v
    state.quad_lp = quad_low + v
    return band, band - 2 * quad_low
end

-- The two corners straddle the swing frequency symmetrically. At that
-- frequency the I and D phase shifts cancel, preserving the measured lead.
local corner, weight = 0.25, 0.12
local center_gain = 1 + 2 * weight * corner / (1 + corner^2)

local function pid_axis(state, input, g)
    local i_step = corner * g / (1 + corner * g)
    local d_step = g / (corner + g)
    local i_mid = state.integral + i_step * (input - state.integral)
    local d_mid = state.derivative_lp + d_step * (input - state.derivative_lp)
    state.derivative_lp = 2 * d_mid - state.derivative_lp
    return input + weight / corner * (i_mid + input - d_mid), i_mid
end

local function commit_integral(state, midpoint, input, g, constrained)
    -- With integration blocked the filter still leaks its stored value.
    if constrained then midpoint = midpoint - corner * g / (1 + corner * g) * input end
    state.integral = 2 * midpoint - state.integral
end

local function restart_cycles(self)
    self.cycle_dt, self.cycle_sum, self.poor_cycles = 0, 0, 0
    self.last_mean = nil
end

-- Compare complete, equal-duration windows; callback timing can be irregular.
-- Two successive poor cycles lower authority. The optional decay floor is
-- measured in passive loaded hover. Default to detecting sustained growth.
local function envelope_trip(self, dt)
    local period = 2 * math.pi / self.omega
    local portion = math.min(dt, period - self.cycle_dt)
    self.cycle_dt = self.cycle_dt + portion
    self.cycle_sum = self.cycle_sum + portion * self.envelope
    if self.cycle_dt < period then return false end
    local mean = self.cycle_sum / period
    local ratio = self.min_decay > 0 and (1 - self.min_decay) or 1.25
    if self.last_mean and mean > ratio * self.last_mean then
        self.poor_cycles = self.poor_cycles + 1
    else
        self.poor_cycles = 0
    end
    self.last_mean = mean
    self.cycle_dt = dt - portion
    self.cycle_sum = self.cycle_dt * self.envelope
    if self.poor_cycles < 2 then return false end
    self.poor_cycles = 0
    if self.backoff < 1 then return true end
    self.backoff = 0.5
    return false
end

local function idle_pid(self, state)
    self.adapt_state, self.gain = state, 0
    self.kp, self.ki, self.kd = 0, 0, 0
    self.limited_n, self.limited_e = 0, 0
    self.last_n, self.last_e = 0, 0
    self.north.integral, self.east.integral = 0, 0
    self.north.derivative_lp, self.east.derivative_lp = 0, 0
    restart_cycles(self)
end

local function delayed_command(history, t)
    local left, right = 1, #history
    while left < right do
        local mid = (left+right+1) // 2
        if history[mid].time <= t then left = mid else right = mid-1 end
    end
    local lo, hi = history[left], history[left+1]
    if not hi or t <= lo.time then return lo.n, lo.e end
    local f = (t - lo.time) / (hi.time-lo.time)
    return lo.n + f*(hi.n-lo.n), lo.e + f*(hi.e-lo.e)
end

-- The state is relative displacement times mu*w^2 (equivalent horizontal
-- cable acceleration) and its rate. The pendulum is forced by actual pivot
-- acceleration. An independent force estimate corrects both states.
local function sway_axis(s, cmd, accel, dt, w, mu, rotor_step, correction, bias_step, trim_step)
    s.rotor = s.rotor + rotor_step*(cmd-s.rotor)
    local residual = accel-s.rotor
    s.bias = s.bias + bias_step*(residual-s.bias)
    s.trim = s.trim + trim_step*(s.rotor-s.trim)
    local x = s.x + dt*s.rate
    local rate = s.rate - dt*(w*w*(s.x + mu*accel) + 0.05*w*s.rate)
    local innovation = residual-s.bias-x-0.05/w*rate
    s.x = x + correction*(2-correction)*innovation
    s.rate = rate + correction^2/dt*innovation
    return innovation
end

local function initial_axis(cmd, accel)
    return {rotor=cmd, trim=cmd, bias=accel-cmd, x=0, rate=0}
end

-- Sling kinematics in the earth frame. Absolute load speed is integrated from
-- the horizontal cable force; relative displacement uses measured pivot speed.
-- Starting from quiet hover this also follows motion caused by an airframe gust.
local function new_motion_axis(pivot_v)
    return {x=0, v=pivot_v, last_pivot=pivot_v, velocity_accel=0, imu_accel=0}
end

local function motion_axis(s, pivot_v, accel, dt, w, alpha)
    local old_v = s.v
    local relative = old_v - pivot_v
    s.v = old_v - dt*(s.x + 0.05*w*relative)
    s.x = s.x + 0.5*dt*w*w*(old_v-s.last_pivot + s.v-pivot_v)

    -- Compare velocity-derived and IMU acceleration over the same bandwidth.
    local measured = (pivot_v-s.last_pivot)/dt
    s.velocity_accel = s.velocity_accel + alpha*(measured-s.velocity_accel)
    s.imu_accel = s.imu_accel + alpha*(0.5*(accel+(s.last_accel or accel))-s.imu_accel)
    s.last_pivot, s.last_accel = pivot_v, accel
    return s.x, s.v-pivot_v
end

-- At most 26 samples per half-period including the bracketing samples,
-- independent of callback rate and rope length.
local function previous_half_cycle(history, now, half_period, n, e)
    if #history == 0 or now-history[#history].time >= half_period/24 then
        history[#history+1] = {time=now, n=n, e=e}
    end
    local t = now-half_period
    while #history > 1 and history[2].time <= t do table.remove(history, 1) end
    if history[1].time > t then return 0, 0 end
    return delayed_command(history, t)
end

local function correct_motion(self, dt, w, mu, an, ae, vn, ve, priming)
    if not self.motion then
        self.motion = {n=new_motion_axis(vn), e=new_motion_axis(ve),
            history={}, last_n=0, last_e=0, onset_weight=0}
    end
    local motion = self.motion
    local alpha = 1-math.exp(-2*w*dt)
    local n, e = motion.n, motion.e
    local xn, rn = motion_axis(n, vn, an, dt, w, alpha)
    local xe, re = motion_axis(e, ve, ae, dt, w, alpha)
    local force_n, force_e, force_xn, force_xe, force_rn, force_re = 0, 0, 0, 0, 0, 0
    for _, m in ipairs(self.models) do
        force_n = force_n + m.weight*(an-m.n.rotor-m.n.bias)
        force_e = force_e + m.weight*(ae-m.e.rotor-m.e.bias)
        force_xn, force_xe = force_xn+m.weight*m.n.x/mu, force_xe+m.weight*m.e.x/mu
        force_rn = force_rn + m.weight*m.n.rate/(w*w*mu)
        force_re = force_re + m.weight*m.e.rate/(w*w*mu)
    end
    -- A freely swinging missing initial condition has opposite force errors
    -- half a period apart. An abrupt load onset can be recognized earlier
    -- when a matching change in body velocity corroborates the IMU.
    local dn = force_n - mu*(xn+0.05*w*rn)
    local de = force_e - mu*(xe+0.05*w*re)
    local hn, he = previous_half_cycle(motion.history, self.time, math.pi/w, dn, de)
    local noise = self.cfg.noise_mps2
    local noise_power = math.max(1e-12, noise^2)
    local harmonic = 2*math.max(0, -(dn*hn+de*he))/(noise_power+dn^2+de^2+hn^2+he^2)
    local jump = math.sqrt((dn-motion.last_n)^2+(de-motion.last_e)^2)
    motion.last_n, motion.last_e = dn, de
    if not priming and jump > math.max(10*noise, 5*dt*w*mu) then motion.onset_weight=1 end
    motion.onset_weight = motion.onset_weight*math.exp(-0.18*w*dt)

    local dot = n.velocity_accel*n.imu_accel + e.velocity_accel*e.imu_accel
    local power = n.velocity_accel^2+e.velocity_accel^2+n.imu_accel^2+e.imu_accel^2
    local agreement = 2*math.max(0, dot)/(noise_power+power)
    local pull = math.max(motion.onset_weight, harmonic)*agreement*(1-math.exp(-1.8*w*dt))
    n.x, e.x = xn+pull*(force_xn-xn), xe+pull*(force_xe-xe)
    n.v, e.v = vn+rn+pull*(force_rn-rn), ve+re+pull*(force_re-re)
    return n.x, n.v-vn, e.x, e.v-ve
end

local function predict_velocity(self, dt, kg, an, ae, vel_n, vel_e)
    local cfg = self.cfg
    local w = math.sqrt(9.80665/cfg.cable_length_m)
    local mu = kg/cfg.airframe_kg
    self.model_time = self.model_time + dt
    local priming = self.model_time < math.max(2*math.pi/self.omega,
        2*self.models[3].tau + self.models[3].delay)
    local bias_step = priming and dt/self.model_time or 1-math.exp(-0.025*w*dt)
    local trim_step = 1-math.exp(-0.06*w*dt)
    local corr = 1-math.exp(-4*w*dt)
    local score_step = 1-math.exp(-1.5*w*dt)
    local floor = math.max(1e-12, (0.33*cfg.noise_mps2)^2)
    local min_score = math.huge
    for _, m in ipairs(self.models) do
        local n, e = delayed_command(self.samples, self.time-m.delay)
        n, e = cfg.model_gain*n, cfg.model_gain*e
        if not m.n then m.n, m.e = initial_axis(n, an), initial_axis(e, ae) end
        local step = m.tau == 0 and 1 or 1-math.exp(-dt/m.tau)
        local dn = sway_axis(m.n,n,an,dt,w,mu,step,corr,bias_step,trim_step)
        local de = sway_axis(m.e,e,ae,dt,w,mu,step,corr,bias_step,trim_step)
        m.score = m.score + score_step*(dn*dn + de*de - m.score)
        min_score = math.min(min_score, m.score)
    end
    local sum = 0
    for _, m in ipairs(self.models) do
        m.preference = m.prior*((floor+min_score)/(floor+m.score))^5
        sum = sum + m.preference
    end
    local smooth = 1-math.exp(-3*w*dt)
    local vn, ve, energy = 0, 0, 0
    local guarded = cfg.adaptive == 3
    local kn, rn, ke, re
    if guarded then
        kn, rn, ke, re = correct_motion(self, dt, w, mu, an, ae, vel_n, vel_e, priming)
    end
    for _, m in ipairs(self.models) do
        m.weight = m.weight + smooth*(m.preference/sum-m.weight)
        local n, e = m.n, m.e
        if guarded then
            vn = vn + m.weight*(1.3*(m.cn*kn + m.sn*w*rn) - 0.6*(n.rotor-n.trim))
            ve = ve + m.weight*(1.3*(m.ce*ke + m.se*w*re) - 0.6*(e.rotor-e.trim))
        else
            vn = vn + m.weight*(1.3*(m.cn*n.x + m.sn*n.rate/w)/mu - 0.6*(n.rotor-n.trim))
            ve = ve + m.weight*(1.3*(m.ce*e.x + m.se*e.rate/w)/mu - 0.6*(e.rotor-e.trim))
            energy = energy + m.weight*(n.x^2 + e.x^2 + (n.rate^2 + e.rate^2)/w^2)
        end
    end
    if guarded then energy = mu^2*(kn^2 + ke^2 + w*w*(rn^2 + re^2)) end
    self.activity = math.sqrt(energy)
    return vn, ve, priming
end

local function adaptive_velocity(self, dt, g, pn, pe, kg, rn, re, an, ae, observe_only, vn, ve)
    local cfg = self.cfg
    if cfg.feedback_gain_s == 0 then
        idle_pid(self, 5)
        return 0, 0, true, rn, re
    end
    kg = qualified_mass(kg, cfg)
    if not kg then
        if self.mass_qualified then
            self:reset()
            return 0, 0, false, rn, re, true, "mass"
        end
        idle_pid(self, 1)
        return 0, 0, false, rn, re
    end
    self.mass_qualified = true
    local light_share = (cfg.full_kg - kg) / (cfg.full_kg - cfg.reference_kg)
    local ceiling = cfg.heavy_gain_s + light_share * (cfg.feedback_gain_s - cfg.heavy_gain_s)
    if ceiling <= 1e-8 then
        if self.models and self.adapt_state ~= 4 then
            self.models = make_models(cfg, math.sqrt(9.80665/cfg.cable_length_m))
            self.motion = nil
            self.model_time, self.recent_peak, self.activity = 0, 0, 0
            self.episode_s, self.quiet_s = 0, 0
        end
        idle_pid(self, 4)
        return 0, 0, false, rn, re
    end
    local measure = self.envelope
    local fn, fe
    if self.models then
        local priming
        fn, fe, priming = predict_velocity(self, dt, kg, an, ae, vn, ve)
        if priming then
            idle_pid(self, 0)
            return 0, 0, false, rn, re
        end
        if not between(self.activity, 0, 2*cfg.max_residual_mps2)
            or not between(math.abs(fn)+math.abs(fe),0,1e6) then
            self:reset()
            return 0, 0, false, rn, re, true
        end
        measure = math.min(self.activity, self.envelope)
        if observe_only then
            -- The low switch keeps the estimator current without accumulating
            -- control authority, episode time, or actuator slew history.
            idle_pid(self, 0)
            return 0, 0, false, rn, re
        end
        -- Let the native hover loop finish small residual oscillations.
        -- Restore authority immediately for a new large disturbance.
        self.recent_peak = math.max(measure, self.recent_peak*math.exp(-dt*self.omega/(16*math.pi)))
    end
    if measure <= cfg.noise_mps2 then
        if self.models then
            self.quiet_s = self.quiet_s + dt
            if self.quiet_s >= 2*math.pi/self.omega then self.episode_s = 0 end
        end
        idle_pid(self, 2)
        return 0, 0, true, rn, re
    end
    local confidence = math.min(1, measure / cfg.noise_mps2 - 1)
    if confidence < 1 then
        restart_cycles(self)
    elseif envelope_trip(self, dt) then
        local env, backoff = self.envelope, self.backoff
        self:reset()
        self.trip_envelope, self.trip_backoff = env, backoff
        return 0, 0, false, rn, re, true, self.min_decay > 0 and "decay" or "growth"
    end
    local gain_request = ceiling * confidence * self.backoff
    self.adapt_state = 3
    if self.models then
        self.quiet_s = 0
        self.episode_s = self.episode_s + dt
        -- A sustained rotor mismatch or external force can mimic swing.
        -- Bound each corrective episode even when the growth detector is silent.
        if self.episode_s >= 3*(2*math.pi)/self.omega then
            local env, backoff = self.envelope, self.backoff
            self:reset()
            self.trip_envelope, self.trip_backoff = env, backoff
            return 0, 0, false, rn, re, true, "burst"
        end
        local tail_scale = math.max(0.05, math.min(1, 2*measure/self.recent_peak))
        self.gain = gain_request*tail_scale
        local n, e = self.gain*fn, self.gain*fe
        local norm = math.sqrt(n*n+e*e)
        if norm > cfg.max_offset_mps then
            n, e = n*cfg.max_offset_mps/norm, e*cfg.max_offset_mps/norm
        end
        local dn, de = n-self.last_n, e-self.last_e
        local delta = math.sqrt(dn*dn+de*de)
        local slew = 2*self.omega*dt*cfg.max_offset_mps
        if delta > slew then
            n, e = self.last_n+dn*slew/delta, self.last_e+de*slew/delta
        end
        self.last_n, self.last_e = n, e
        return n, e, true, rn, re
    end
    -- PID mode limits gain increases to one full range per swing period.
    self.gain = math.min(gain_request,self.gain + dt*self.omega/(2*math.pi)*cfg.feedback_gain_s)
    self.kp = self.gain / center_gain
    self.ki, self.kd = self.kp * weight * self.omega, self.kp * weight / self.omega
    local n, i_n = pid_axis(self.north, pn, g)
    local e, i_e = pid_axis(self.east, pe, g)
    n, e = self.kp * n, self.kp * e
    local speed = math.sqrt(n^2 + e^2)
    local saturated = speed > cfg.max_offset_mps
    local blocked = (saturated and n * pn + e * pe > 0)
        or self.limited_n * pn + self.limited_e * pe > 0
    commit_integral(self.north, i_n, pn, g, blocked)
    commit_integral(self.east, i_e, pe, g, blocked)
    if saturated then
        local scale = cfg.max_offset_mps / speed
        n, e = n * scale, e * scale
    end
    return n, e, true, rn, re
end

function Filter:update(dt, cn, ce, an, ae, payload_kg, observe_only, vn, ve)
    if not between(dt, 0.005, 0.12) or not between(cn, -30, 30) or not between(ce, -30, 30)
        or not between(an, -30, 30) or not between(ae, -30, 30)
        or (self.cfg.adaptive == 3 and (not between(vn,-5,5) or not between(ve,-5,5))) then
        self:reset()
        return 0, 0, false, 0, 0, true
    end
    self.time = self.time + dt
    local cfg, history = self.cfg, self.samples
    local t = self.time - cfg.model_delay_s
    history[#history + 1] = { time = self.time, n = cn, e = ce }
    local oldest = self.models and self.time-self.models[3].delay or t
    while #history > 1 and history[2].time <= oldest do table.remove(history, 1) end
    local n, e = delayed_command(history, t)
    if not self.north then
        self.north = axis(n, an, cfg.model_gain)
        self.east = axis(e, ae, cfg.model_gain)
    end
    local alpha = cfg.model_tau_s == 0 and 1 or 1 - math.exp(-dt / cfg.model_tau_s)
    local g = math.tan(0.5 * self.omega * dt)
    local scale = 1 / (1 + g * (1 + g))
    local rn, qn = observe(self.north, n, an, alpha, cfg.model_gain, g, scale)
    local re, qe = observe(self.east, e, ae, alpha, cfg.model_gain, g, scale)
    local amplitude = math.sqrt(rn^2 + re^2)
    if amplitude > cfg.max_residual_mps2 then
        self:reset()
        return 0, 0, false, rn, re, true
    end
    if (cfg.adaptive or 0) > 0 then
        local envelope = math.sqrt(rn^2 + re^2 + qn^2 + qe^2)
        -- Smooth magnitude, not the signed X/Y signal. Rotation in N/E
        -- leaves this quantity unchanged.
        self.envelope = self.envelope + (1 - math.exp(-self.omega * dt)) * (envelope - self.envelope)
    end
    local warmup = math.max(4 * math.pi / self.omega, 4 * cfg.model_tau_s + cfg.model_delay_s)
    if self.time < warmup and not self.models then return 0, 0, false, rn, re end
    -- Near hover, line force on the aircraft points towards the load. A
    -- velocity offset in this direction moves the suspension point with it.
    local gain = cfg.feedback_gain_s * math.min(1, (self.time - warmup) / 2)
    local pn, pe = rn * self.cn + qn * self.sn, re * self.ce + qe * self.se
    if (cfg.adaptive or 0) > 0 then
        return adaptive_velocity(self, dt, g, pn, pe, payload_kg, rn, re, an, ae, observe_only, vn, ve)
    end
    local magnitude = math.sqrt(pn^2 + pe^2)
    if magnitude * gain > cfg.max_offset_mps then gain = cfg.max_offset_mps / magnitude end
    return pn * gain, pe * gain, true, rn, re
end

return damping
end)()
local key, prefix = 196, "HSL_"
local settings = {
    {"RPM_REF", 0}, {"RPM_IDX", 0}, {"RATIO", 1}, {"EMPTY", 0},
    {"LOADED", 0}, {"CAL_KG", 0}, {"LENGTH", 0}, {"MODEL_K", 0},
    {"TAU", 0}, {"DELAY", 0}, {"GAIN", 0}, {"VMAX", 0.20},
    {"RPM_REF2", 0}, {"EMPTY2", 0}, {"LOADED2", 0},
    {"PERIOD", 0}, {"LEAD_N", -999}, {"LEAD_E", -999}, {"PROBE", 0},
    {"ADAPT", 0}, {"GREF_KG", 0}, {"GHEAVY", 0}, {"NOISE", 0}, {"DEC_MIN", 0},
    {"MACH_KG", 0},
}
assert(param:get("FRAME_CLASS") == 6, "HSL requires single-rotor TradHeli (FRAME_CLASS=6)")
assert(param:add_table(key, prefix, #settings), "HSL parameter key unavailable")
local p = {}
for i, entry in ipairs(settings) do
    assert(param:add_param(key, i, entry[1], entry[2]), "HSL parameter init failed")
    p[entry[1]] = Parameter(prefix .. entry[1])
end

local function finite(x)
    return type(x) == "number" and x > -math.huge and x < math.huge
end

local cfg, mass_config, observer, model_error, probe_hz
local probe_time = 0
local estimator = mass.new()
local function configure()
    cfg = {}
    for name, handle in pairs(p) do cfg[name] = handle:get() end
    mass_config = {
        rpm_reference = cfg.RPM_REF, empty_collective = cfg.EMPTY,
        loaded_collective = cfg.LOADED, known_mass_kg = cfg.CAL_KG,
        rpm_reference2 = cfg.RPM_REF2, empty_collective2 = cfg.EMPTY2, loaded_collective2 = cfg.LOADED2,
        stable_seconds = 5, rpm_tolerance = 0.03,
    }
    observer, model_error = damping.new({
        cable_length_m = cfg.LENGTH, model_gain = cfg.MODEL_K, model_tau_s = cfg.TAU,
        model_delay_s = cfg.DELAY, feedback_gain_s = cfg.GAIN, max_offset_mps = cfg.VMAX,
        max_residual_mps2 = 2.0, period_s = cfg.PERIOD,
        lead_n_deg = cfg.LEAD_N, lead_e_deg = cfg.LEAD_E,
        adaptive = cfg.ADAPT, reference_kg = cfg.GREF_KG, full_kg = cfg.CAL_KG,
        heavy_gain_s = cfg.GHEAVY, noise_mps2 = cfg.NOISE, min_decay_frac = cfg.DEC_MIN,
        airframe_kg = cfg.MACH_KG,
    })
    probe_hz = nil
    if cfg.PROBE ~= 0 then
        observer, model_error = nil, "probe needs GAIN=0 and valid settings"
        if (cfg.PROBE == 1 or cfg.PROBE == 2) and cfg.GAIN == 0
            and cfg.VMAX >= 0.05 and cfg.VMAX <= 0.5 then
            probe_hz = damping.frequency(cfg.LENGTH, cfg.PERIOD)
        end
    end
    estimator:reset()
end

local zero, position_offset, velocity_offset = Vector3f(), Vector3f(), Vector3f()
local owns_offset, selected, saw_off = false, false, false
local observing_off = false
local function release_offset()
    if owns_offset then
        assert(poscontrol:set_posvelaccel_offset(zero, zero, zero), "cannot clear offset")
        owns_offset = false
    end
    position_offset:x(0)
    position_offset:y(0)
end
local function disengage()
    release_offset()
    if (selected or observing_off) and observer then observer:reset() end
    selected, observing_off = false, false
    probe_time = 0
end

-- Apply a consistent position/velocity pair. Leaky integration restores the
-- original hover point; bound both the speed and the total horizontal travel.
local function apply_velocity(vn, ve, dt)
    local x, y = position_offset:x(), position_offset:y()
    vn, ve = vn - 0.3 * x, ve - 0.3 * y
    local requested_n, requested_e = vn, ve
    local speed = math.sqrt(vn^2 + ve^2)
    local clipped = speed > cfg.VMAX
    if clipped then vn, ve = vn * cfg.VMAX / speed, ve * cfg.VMAX / speed end
    local nx, ny = x + dt * vn, y + dt * ve
    local length = math.sqrt(nx^2 + ny^2)
    if length > 0.4 then
        nx, ny = nx * 0.4 / length, ny * 0.4 / length
        clipped = true
    end
    vn, ve = (nx - x) / dt, (ny - y) / dt
    position_offset:x(nx)
    position_offset:y(ny)
    velocity_offset:x(vn)
    velocity_offset:y(ve)
    owns_offset = true
    assert(poscontrol:set_posvelaccel_offset(position_offset, velocity_offset, zero), "offset rejected")
    if clipped then return vn, ve, requested_n - vn, requested_e - ve end
    return vn, ve, 0, 0
end

local function hold_mode()
    local mode = vehicle:get_mode()
    if mode == 5 then return true end -- Loiter
    if mode ~= 3 then return false end -- Auto
    local cmd = mission:get_current_nav_id()
    return cmd == 17 or cmd == 19 -- NAV_LOITER_UNLIM or NAV_LOITER_TIME
end

local function negligible(v)
    return v and math.abs(v:x()) < 0.001 and math.abs(v:y()) < 0.001 and math.abs(v:z()) < 0.001
end

local function offset_available()
    local pos, vel, acc = poscontrol:get_posvelaccel_offset()
    return negligible(pos) and negligible(vel) and negligible(acc)
end

local function switch_position()
    if not rc:has_valid_input() then return -1 end
    local ch = rc:find_channel_for_option(300)
    return ch and ch:get_aux_switch_pos() or -1
end

local function sample_head()
    if not finite(cfg.RPM_IDX) or cfg.RPM_IDX ~= math.floor(cfg.RPM_IDX)
        or cfg.RPM_IDX < 0 or cfg.RPM_IDX > 1 then return nil, nil end
    local col, rpm = mass.sample_inputs(cfg.RPM_IDX)
    if not finite(rpm) or not finite(cfg.RATIO) or cfg.RATIO <= 0 then return col, nil end
    return col, rpm / cfg.RATIO
end

local function say(s) gcs:send_text(6, "HSL " .. s) end
local previous_armed = false
local last_update, last_report = millis(), millis()
local api_ok, getter = pcall(function() return poscontrol.get_accel_target end)
local has_target = api_ok and type(getter) == "function"
local last_state, last_mass_status
local last_pid_log, last_pid_state = millis(), nil
local fault_code = {mass = 1, growth = 2, decay = 3, burst = 4}
local function update_state(s)
    if s ~= last_state then say(s) end
    last_state = s
end
local function report_pid(now, kg, fault, reason)
    local state = fault and 6 or observer.adapt_state
    if state == last_pid_state and (now - last_pid_log):tofloat() < 200 then return end
    local cause = fault_code[reason] or 0
    logger:write("HSLA", "State,Kg,Env,Gain,Kp,Ki,Kd,Back,Cause", "BfffffffB",
        state, kg or -1, observer.trip_envelope or observer.envelope, observer.gain,
        observer.kp, observer.ki, observer.kd, observer.trip_backoff or observer.backoff, cause)
    if observer.models then
        logger:write("HSLF", "Act,W0,W1,W2", "ffff", observer.activity,
            observer.models[1].weight, observer.models[2].weight, observer.models[3].weight)
    end
    last_pid_log, last_pid_state = now, state
end
local function report_mass(now, sample)
    if (now - last_report):tofloat() < 1000 then return end
    last_report = now
    gcs:send_named_float("HSkg", sample.payload_kg or -1)
    gcs:send_named_float("HScol", sample.collective_mean or -1)
    gcs:send_named_float("HSrpm", sample.rpm_mean or -1)
    if last_mass_status ~= sample.status then say("mass " .. sample.status) end
    last_mass_status = sample.status
    if arming:is_armed() then
        logger:write("HSLM", "Col,RPM,Kg,Valid", "fffB", sample.collective_mean or -1,
            sample.rpm_mean or -1, sample.payload_kg or -1, sample.payload_kg and 1 or 0)
    end
end

local function step()
    local now = millis()
    local dt = (now - last_update):tofloat() * 0.001
    last_update = now
    local armed = arming:is_armed()
    if armed ~= previous_armed then
        disengage()
        saw_off = false
        if armed then configure() end
        previous_armed = armed
    end

    local sw = switch_position()
    local airborne = armed and vehicle:get_likely_flying() and motors:get_interlock()
        and not vehicle:is_taking_off() and not vehicle:is_landing()
    local healthy = ahrs:healthy() and not vehicle:has_ekf_failsafed()
    local vel = ahrs:get_velocity_NED()
    local roll, pitch = ahrs:get_roll(), ahrs:get_pitch()
    local tilt = finite(roll) and finite(pitch) and math.deg(math.acos(math.max(-1, math.min(1,
        math.cos(roll) * math.cos(pitch))))) or math.huge
    local speed = vel and math.sqrt(vel:x()^2 + vel:y()^2)
    local col, rpm = sample_head()
    local sample = estimator:update({
        dt_s = dt, collective = col, rpm = rpm, climb_mps = vel and -vel:z(),
        horizontal_mps = speed, tilt_deg = tilt, eligible = airborne and healthy,
    }, mass_config)
    local target = has_target and poscontrol:get_accel_target() or nil
    local head_ok = finite(rpm) and finite(cfg.RPM_REF) and cfg.RPM_REF > 0
        and math.abs(rpm / cfg.RPM_REF - 1) <= 0.03
    local in_envelope = target and airborne and healthy and hold_mode() and vel and
        speed < 1.5 and math.abs(vel:z()) < 0.45 and tilt < 12 and dt > 0 and dt <= 0.12
    local accel = in_envelope and ahrs:body_to_earth(ahrs:get_accel()) or nil
    local valid = accel and finite(target:x()) and finite(target:y())
        and finite(accel:x()) and finite(accel:y())
    local vn, ve, rn, re = 0, 0, 0, 0
    if (sw == 0 or sw == 1) and valid and head_ok and cfg.ADAPT == 3
        and observer and observer.models and not probe_hz then
        if selected then disengage() end
        observing_off = true
        local _, _, _, passive_n, passive_e, fault = observer:update(dt, target:x(), target:y(),
            accel:x(), accel:y(), sample.payload_kg, true, vel:x(), vel:y())
        saw_off = not fault
        rn, re = passive_n, passive_e
        if fault then
            disengage()
            update_state("damp OFF; observer reset")
        else
            update_state("damp OFF")
        end
    elseif sw ~= 2 or not valid or not head_ok or not (observer or probe_hz) then
        disengage()
        -- A high switch across a loss of eligibility must be cycled in flight.
        saw_off = airborne and (sw == 0 or sw == 1) and (cfg.ADAPT ~= 3 or (valid and head_ok))
        if sw ~= 2 then update_state("damp OFF")
        elseif not has_target then update_state("damp needs accel-target API")
        elseif not (observer or probe_hz) then update_state("damp " .. (model_error or "setup required"))
        elseif not head_ok then update_state("damp RPM outside calibration")
        else update_state("damp outside hover envelope") end
    elseif saw_off and not selected and not offset_available() then
        disengage()
        saw_off = false
        update_state("position offset already in use")
    elseif saw_off or selected then
        saw_off, selected, observing_off = false, true, false
        if probe_hz then
            probe_time = probe_time + dt
            local cycles = probe_time * probe_hz
            if cycles >= 8 then
                disengage()
                update_state("phase probe finished")
            else
                local u = 0.05 * math.min(1, cycles) * math.sin(2 * math.pi * cycles)
                if cfg.PROBE == 1 then vn = u else ve = u end
                vn, ve = apply_velocity(vn, ve, dt)
                logger:write("HSLP", "Axis,U,VN,VE,Hz,RPM", "Bfffff",
                    cfg.PROBE - 1, u, vel:x(), vel:y(), probe_hz, rpm)
                update_state("EMPTY-RIG phase probe running")
            end
        else
            local ready, fault, reason
            vn, ve, ready, rn, re, fault, reason =
                observer:update(dt, target:x(), target:y(), accel:x(), accel:y(),
                    sample.payload_kg, false, vel:x(), vel:y())
            if cfg.ADAPT ~= 0 then report_pid(now, sample.payload_kg, fault, reason) end
            if fault then
                disengage()
                if reason == "burst" then update_state("fast damping timeout; cycle switch")
                elseif reason == "decay" then update_state("PID decay too slow; cycle switch")
                elseif reason == "growth" then update_state("PID swing band growing; cycle switch")
                elseif reason == "mass" then update_state("PID mass lost; cycle switch")
                else update_state("damp tripped; cycle switch") end
            elseif ready and cfg.GAIN == 0 then
                update_state("damp monitor only")
            elseif cfg.ADAPT ~= 0 and observer.adapt_state == 1 then
                update_state("PID waiting for in-range mass")
            elseif cfg.ADAPT ~= 0 and observer.adapt_state == 4 then
                release_offset()
                update_state("PID zero gain at this mass")
            elseif cfg.ADAPT ~= 0 and observer.adapt_state == 2 and not owns_offset then
                update_state("PID below noise floor")
            elseif ready then
                if not owns_offset and not offset_available() then
                    disengage()
                    update_state("position offset already in use")
                else
                    vn, ve, observer.limited_n, observer.limited_e = apply_velocity(vn, ve, dt)
                    if cfg.ADAPT == 0 then update_state("damp ON")
                    elseif observer.adapt_state == 2 then update_state("PID below noise floor")
                    elseif cfg.ADAPT == 3 then update_state("guarded damping ON")
                    elseif cfg.ADAPT == 2 then update_state("fast damping ON")
                    else update_state("adaptive PID ON") end
                end
            else
                update_state("damp observing")
            end
        end
    else
        update_state("cycle damp switch LOW then HIGH")
    end
    if valid then
        logger:write("HSLD", "CN,CE,AN,AE,SW,VN,VE,ON,OE,RPM,RN,RE,Use", "ffffbfffffffB",
            target:x(), target:y(), accel:x(), accel:y(), sw, vel:x(), vel:y(), vn, ve,
            rpm or -1, rn, re, owns_offset and 1 or 0)
    end
    report_mass(now, sample)
end

configure()
say("loaded; Scripting1 controls damping")
local function tick()
    local ok, err = pcall(step)
    if not ok then
        pcall(disengage)
        gcs:send_named_float("HSkg", -1)
        gcs:send_text(3, "HSL stopped: " .. tostring(err):sub(-35))
        return -- firmware expires external offset targets if updates stop
    end
    return tick, 40
end
return tick, 40
