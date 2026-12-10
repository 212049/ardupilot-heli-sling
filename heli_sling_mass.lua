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
