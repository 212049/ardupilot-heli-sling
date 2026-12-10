-- Single-main-rotor ArduHeli, H7 build with Lua, tested API target Copter-4.7.
-- Install helper modules in APM/scripts/modules. See README_zh.md before enabling.
local mass = require("heli_sling_mass")
local damping = require("heli_sling_damp")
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
