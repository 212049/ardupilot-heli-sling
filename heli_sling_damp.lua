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
