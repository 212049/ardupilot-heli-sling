"""Exercise the released Lua modules in a deliberately simplified hover model."""

import bisect
import cmath
import json
import math
import statistics
import sys
from dataclasses import asdict, dataclass, replace
from pathlib import Path


HERE = Path(__file__).resolve().parent
SOURCES = HERE.parent if (HERE.parent / "APM/scripts/heli_sling.lua").is_file() else HERE.parents[1]
from lupa.lua53 import LuaRuntime


G = 9.80665
CONTROL_DT = 0.04
PHYSICS_DT = 0.01
VELOCITY_GAIN = 2.4
POSITION_GAIN = 0.70
SWING_ONSET = 12
PENDULUM_DAMPING_RATIO = 0.025


@dataclass(frozen=True)
class Configuration:
    name: str
    length_m: float = 2.0
    mass_ratio: float = 0.25
    thrust_gain: float = 0.83
    thrust_lag_s: float = 0.14
    thrust_delay_s: float = 0.06
    offset_lag_s: float = 0.15
    model_gain: float = 0.83
    model_tau_s: float = 0.14
    model_delay_s: float = 0.06
    feedback_gain_s: float = 0.25
    phase_deg: float = 0.0
    period_s: float = 0.0


def phase_at_pendulum_frequency(case):
    """Small-signal unladen velocity-offset to body-translation response."""
    omega = 2 * math.pi / case.period_s if case.period_s else math.sqrt(G / case.length_m)
    s = 1j * omega
    rotor = case.thrust_gain * cmath.exp(-s * case.thrust_delay_s) / (1 + s * case.thrust_lag_s)
    velocity_loop = VELOCITY_GAIN * rotor * s / (
        s**2 + VELOCITY_GAIN * rotor * (s + POSITION_GAIN)
    )
    position_feedforward = (s + POSITION_GAIN) / (s + 0.3)
    return math.degrees(cmath.phase(velocity_loop * position_feedforward / (1 + s * case.offset_lag_s)))


def load_offset_adapter(lua):
    """Execute the exact position/velocity offset helper from the delivered script."""
    main = (SOURCES / "APM/scripts/heli_sling.lua").read_text(encoding="utf-8")
    start = main.index("local function apply_velocity(")
    end = main.index("\nlocal function hold_mode()", start)
    helper = main[start:end]
    return lua.execute("""
        return function(vmax)
            local cfg = { VMAX = vmax }
            local function vector()
                local values = {0, 0}
                return {
                    x = function(_, v) if v ~= nil then values[1] = v end return values[1] end,
                    y = function(_, v) if v ~= nil then values[2] = v end return values[2] end,
                }
            end
            local position_offset, velocity_offset, zero = vector(), vector(), vector()
            local owns_offset = false
            local poscontrol = { set_posvelaccel_offset = function() return true end }
    """ + helper + """
            return {
                apply = function(raw, dt)
                    local velocity = apply_velocity(raw, 0, dt)
                    return position_offset:x(), velocity
                end,
                clear = function()
                    position_offset:x(0)
                    position_offset:y(0)
                end,
            }
        end
    """)


def follow_sample(history_time, history_command, when):
    index = bisect.bisect_right(history_time, when) - 1
    if index < 0:
        return history_command[0]
    if index >= len(history_time) - 1:
        return history_command[-1]
    fraction = (when - history_time[index]) / (history_time[index + 1] - history_time[index])
    return history_command[index] + fraction * (history_command[index + 1] - history_command[index])


def decay_metrics(angles):
    magnitude = list(map(abs, angles))
    peaks = [(0.0, magnitude[0])]
    for index in range(1, len(magnitude) - 1):
        if magnitude[index - 1] <= magnitude[index] > magnitude[index + 1]:
            peaks.append((CONTROL_DT * index, magnitude[index]))
    onset = peaks[0][1]
    early_peaks = [(time, value) for time, value in peaks[:9] if value > 0.02 * onset]
    intervals = [peaks[index + 2][0] - peaks[index][0] for index in range(min(5, len(peaks) - 2))]
    period = statistics.median(intervals)
    times, logarithms = zip(*((time, math.log(value)) for time, value in early_peaks))
    center_time = statistics.fmean(times)
    center_log = statistics.fmean(logarithms)
    slope = sum((t - center_time) * (log - center_log) for t, log in zip(times, logarithms)) / sum(
        (t - center_time) ** 2 for t in times
    )
    return {
        "observed_period_s": period,
        "decay_rate_per_s": -slope,
        "log_decrement_per_cycle": -slope * period,
        "peaks_used": len(early_peaks),
    }


def make_controller(lua, damping, adapter, case):
    cfg = lua.table_from({
        "cable_length_m": case.length_m,
        "model_gain": case.model_gain,
        "model_tau_s": case.model_tau_s,
        "model_delay_s": case.model_delay_s,
        "feedback_gain_s": case.feedback_gain_s,
        "max_offset_mps": 0.20,
        "max_residual_mps2": 2.0,
        "lead_n_deg": case.phase_deg,
        "lead_e_deg": case.phase_deg,
        "period_s": case.period_s,
    })
    observer = damping.new(cfg)
    if isinstance(observer, tuple):
        raise ValueError(observer[1])
    return observer.update, observer, adapter(0.20)


def simulate(lua, damping, adapter, case, active, phase_measurement=False, probe_records=None,
             *, flight_step=None, record=None, initial_angle_rad=0.12, initial_rate_rad_s=0.0,
             rope_damping_ratio=PENDULUM_DAMPING_RATIO):
    if flight_step is None:
        update, observer, offsets = make_controller(lua, damping, adapter, case)
    omega = math.sqrt(G / case.length_m)
    rope_damp = 2 * rope_damping_ratio * omega
    rotor_alpha = -math.expm1(-PHYSICS_DT / case.thrust_lag_s)
    offset_alpha = -math.expm1(-PHYSICS_DT / case.offset_lag_s)
    pos = speed = sway = sway_rate = thrust_accel = 0.0
    effective_pos_offset = effective_vel_offset = 0.0
    history_time, history_command = [], []
    angle_samples = []
    max_offset = 0
    max_speed = 0
    trip_count = 0
    fit_raw = fit_speed = 0j
    period = case.period_s or (2 * math.pi / omega)
    probe_omega = 2 * math.pi / period
    mass_ratio = 0.0 if phase_measurement else case.mass_ratio
    duration = 8 * period if phase_measurement else 48
    for tick in range(round(duration / CONTROL_DT)):
        time = tick * CONTROL_DT
        if not phase_measurement and tick == round(SWING_ONSET / CONTROL_DT):
            sway = case.length_m * initial_angle_rad
            sway_rate = case.length_m * initial_rate_rad_s
        command = VELOCITY_GAIN * (
            POSITION_GAIN * (effective_pos_offset - pos) + effective_vel_offset - speed
        )
        measured = thrust_accel + mass_ratio * (omega**2 * sway + rope_damp * sway_rate)
        history_time.append(time)
        history_command.append(command)
        if phase_measurement:
            cycles = (time + CONTROL_DT) / period
            if cycles >= 8:
                break
            raw_velocity = 0.05 * min(1, cycles) * math.sin(2 * math.pi * cycles)
            if cycles >= 3:
                demod = cmath.exp(-1j * probe_omega * time)
                fit_raw += demod * raw_velocity
                fit_speed += demod * speed
            if probe_records is not None:
                probe_records.append((round(time * 1e6), 0, raw_velocity, speed, 0, 1 / period, 1600))
            pos_offset, velocity_offset = offsets.apply(raw_velocity, CONTROL_DT)
        elif flight_step is not None:
            pos_offset, velocity_offset = flight_step(time, command, measured, speed)
        else:
            output = update(observer, CONTROL_DT, command, 0.0, measured, 0.0)
            if active and output[2]:
                pos_offset, velocity_offset = offsets.apply(output[0], CONTROL_DT)
            else:
                offsets.clear()
                pos_offset, velocity_offset = 0.0, 0.0
            if len(output) > 5 and output[5]:
                trip_count += 1
        max_offset = max(max_offset, abs(velocity_offset))
        if record is not None:
            record(time, math.degrees(sway / case.length_m), pos, speed, velocity_offset)

        for inner in range(round(CONTROL_DT / PHYSICS_DT)):
            instant = time + (inner + 1) * PHYSICS_DT
            delayed = follow_sample(history_time, history_command, instant - case.thrust_delay_s)
            thrust_accel += rotor_alpha * (case.thrust_gain * delayed - thrust_accel)
            effective_pos_offset += offset_alpha * (pos_offset - effective_pos_offset)
            effective_vel_offset += offset_alpha * (velocity_offset - effective_vel_offset)
            relative_accel = omega**2 * sway + rope_damp * sway_rate
            accel = thrust_accel + mass_ratio * relative_accel
            sway_rate += PHYSICS_DT * (-accel - relative_accel)
            sway += PHYSICS_DT * sway_rate
            speed += PHYSICS_DT * accel
            pos += PHYSICS_DT * speed
        if time >= SWING_ONSET:
            angle_samples.append(math.degrees(sway / case.length_m))
            max_speed = max(max_speed, abs(speed))

    if phase_measurement:
        measured = fit_speed / fit_raw
        return {"phase_deg": math.degrees(cmath.phase(measured)), "gain": abs(measured)}
    start = round(8 / CONTROL_DT)
    end = round(24 / CONTROL_DT)
    interior_angles = angle_samples[start:end]
    return {
        "swing_rms_deg_0_to_8_s": math.sqrt(sum(x**2 for x in angle_samples[:start]) / start),
        "swing_rms_deg_8_to_24_s": math.sqrt(sum(x**2 for x in interior_angles) / len(interior_angles)),
        "peak_swing_deg": max(map(abs, angle_samples)),
        "max_velocity_offset_mps": max_offset,
        "max_aircraft_speed_mps": max_speed,
        "observer_trips": trip_count,
        "envelope": decay_metrics(angle_samples),
    }


def simulate_empty_mass(lua, source):
    estimator = source.new()
    update = estimator.update
    config = lua.table_from({
        "rpm_reference": 1600, "empty_collective": 0.45, "loaded_collective": 0.60,
        "known_mass_kg": 5.0, "stable_seconds": 5.0,
    })
    snapshot = lua.table_from({
        "dt_s": CONTROL_DT, "eligible": True, "collective": 0.45, "rpm": 1600,
        "climb_mps": 0.02, "horizontal_mps": 0.05, "tilt_deg": 6.0,
    })
    results = {}
    for description, bias in (("nominal_empty", 0.0), ("empty_with_3_percent_collective_bias", 0.03)):
        estimator.reset(estimator)
        output = None
        for index in range(round(12 / CONTROL_DT)):
            time = index * CONTROL_DT
            snapshot.collective = config.empty_collective + bias + 0.003 * math.sin(2 * math.pi * 1.03 * time)
            snapshot.rpm = 1600 + 3 * math.cos(2 * math.pi * 0.7 * time)
            output = update(estimator, snapshot, config)
        results[description] = dict(output)
    return results


def measure_module_lead(lua, damping):
    """Verify the sign and magnitude of the delivered quadrature branch at resonance."""
    def measure(lead):
        observer = damping.new(lua.table_from({
            "cable_length_m": 2.0, "model_gain": 1.0, "model_tau_s": 0.0, "model_delay_s": 0.0,
            "feedback_gain_s": 0.25, "max_offset_mps": 0.2, "max_residual_mps2": 2.0,
            "lead_n_deg": lead, "lead_e_deg": lead,
        }))
        frequency = math.sqrt(G / 2)
        coefficient = 0j
        for index in range(1400):
            time = CONTROL_DT * index
            sample = 0.25 * math.cos(frequency * time)
            output = observer.update(observer, CONTROL_DT, 0.0, 0.0, sample, sample)
            if time > 12:
                coefficient += output[0] * cmath.exp(-1j * frequency * time)
        return coefficient

    phase_diff = math.degrees(cmath.phase(measure(45) / measure(0)))
    assert abs(phase_diff - 45) < 1, phase_diff
    return phase_diff


def calibrated_case(lua, damping, adapter, case):
    measured_phase = simulate(lua, damping, adapter, case, active=False, phase_measurement=True)
    lead = -measured_phase["phase_deg"]
    if not -150 <= lead <= 150:
        return {"unladen_probe": measured_phase, "rejected": "Identified lead outside Lua range"}
    enabled = simulate(lua, damping, adapter, replace(case, phase_deg=lead), active=True)
    return {"unladen_probe": measured_phase, "configured_lead_deg": lead, "enabled": enabled}


def main():
    vm = LuaRuntime(unpack_returned_tuples=True)
    modules = SOURCES if (SOURCES / "heli_sling_damp.lua").is_file() else HERE
    damping = vm.execute((modules / "heli_sling_damp.lua").read_text(encoding="utf-8"))
    mass = vm.execute((modules / "heli_sling_mass.lua").read_text(encoding="utf-8"))
    adapter = load_offset_adapter(vm)
    cases = [
        Configuration("nominal"),
        Configuration("low_offset_lag", offset_lag_s=0.06),
        Configuration("slow_offset_response", offset_lag_s=0.55),
        Configuration("short_rope", length_m=0.7),
        Configuration("long_rope", length_m=5.0),
        Configuration("heavy_payload", mass_ratio=0.50),
        Configuration("slow_rotor_mismatch", thrust_lag_s=0.35, thrust_delay_s=0.20),
        Configuration("slow_rotor_matched", thrust_lag_s=0.35, thrust_delay_s=0.20, model_tau_s=0.35, model_delay_s=0.20),
        Configuration("gain_mismatch", thrust_gain=0.59),
    ]
    for baseline in (cases[0], cases[4]):
        cases.extend(
            replace(baseline, name=f"{baseline.name}_gain_{gain:.2f}", feedback_gain_s=gain)
            for gain in (0.02, 0.05, 0.10)
        )
    results = []
    for case in cases:
        baseline = simulate(vm, damping, adapter, case, active=False)
        enabled = simulate(vm, damping, adapter, case, active=True)
        measured_phase = simulate(vm, damping, adapter, case, active=False, phase_measurement=True)
        metric = "swing_rms_deg_8_to_24_s"
        phases = sorted({-90, -60, -30, 0, 20, 40, 60, 80, 100, 120, 140, 150,
                         min(150, max(-150, round(-measured_phase["phase_deg"])))})
        sweep = {}
        for lead in phases:
            try:
                run = simulate(vm, damping, adapter, replace(case, phase_deg=lead), active=True)
            except ValueError as exc:
                sweep[lead] = {"rejected": str(exc)}
                continue
            sweep[lead] = {
                "rms_change_percent": 100 * (run[metric] / baseline[metric] - 1),
                "observer_trips": run["observer_trips"],
                "decay_rate_per_s": run["envelope"]["decay_rate_per_s"],
            }
        results.append({
            "case": asdict(case),
            "unladen_offset_to_speed_analytic_phase_deg": phase_at_pendulum_frequency(case),
            "unladen_offset_to_speed_measured": measured_phase,
            "baseline": baseline,
            "enabled": enabled,
            "rms_change_percent": 100 * (enabled[metric] / baseline[metric] - 1),
            "calibrated_at_rope_frequency": calibrated_case(vm, damping, adapter, case),
            "calibrated_at_observed_frequency": calibrated_case(
                vm, damping, adapter, replace(case, period_s=baseline["envelope"]["observed_period_s"]),
            ),
            "lead_sweep": sweep,
        })
    print(json.dumps({
        "closed_loop": results,
        "measured_phase_change_deg_for_45_deg_lead": measure_module_lead(vm, damping),
        "empty_mass": simulate_empty_mass(vm, mass),
    }, indent=2))


if __name__ == "__main__":
    main()
