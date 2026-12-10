"""Held-out tests of the packaged ArduHeli Lua callback on a one-axis hover model."""

import argparse
import hashlib
import json
import math
import random
import statistics
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import closed_loop_synthetic as physics


DT = physics.CONTROL_DT
ONSET = physics.SWING_ONSET
END = 48
VMAX = 0.20
RPM = 1500
BARE_KG = 10.0
MODES = {"off": 0, "fixed": 0, "legacy": 1, "fast": 2, "guarded": 3}
APP = physics.SOURCES / "APM/scripts/heli_sling.lua"
MOCKS = Path(__file__).with_name("mocks.lua")


@dataclass(frozen=True)
class Fixture:
    name: str
    rope_m: float
    load_kg: float
    angle_deg: float
    rate_deg_s: float
    axis: str = "N"
    thrust_lag_s: float = 0.14
    thrust_delay_s: float = 0.06
    offset_lag_s: float = 0.15
    imu_sigma_mps2: float = 0.006
    # Only mismatches deliberately declared here change the plant after calibration.
    loaded_thrust_lag_s: float | None = None
    loaded_delay_s: float | None = None
    loaded_offset_lag_s: float | None = None
    rope_damping_ratio: float = physics.PENDULUM_DAMPING_RATIO


# Values fixed before running the new controller. "Inertia" variation here is
# lumped rotor response time; this scalar plant has no separate blade inertia.
FIXTURES = (
    Fixture("nominal", 2.0, 3.0, 5.5, 0.0),
    Fixture("opposite_phase", 1.7, 3.7, -4.2, 7.0, "E"),
    Fixture("long_negative_velocity", 3.6, 4.4, 6.0, -9.0, "E", offset_lag_s=0.21),
    Fixture("light_in_range", 2.8, 2.7, -6.0, -4.0, thrust_lag_s=0.12),
    Fixture("heavy_offset_lag", 3.1, 4.8, -5.0, 8.0, "E", offset_lag_s=0.28),
    Fixture("higher_rotor_inertia", 2.4, 3.2, 4.5, 6.0, thrust_lag_s=0.20),
    Fixture("noisy_long_rope", 4.1, 3.6, 3.5, -8.0, imu_sigma_mps2=0.045),
    Fixture("post_probe_rotor_slowdown", 2.0, 3.0, -4.5, 6.0, "E",
            loaded_thrust_lag_s=0.32, loaded_delay_s=0.16),
    Fixture("post_probe_offset_slowdown", 2.3, 4.0, 5.5, -4.0, loaded_offset_lag_s=0.50),
    Fixture("short_rope", 0.62, 3.0, 5.0, -3.0),
    Fixture("light_below_mass_anchor", 2.6, 1.8, -5.0, 5.0),
)

# Second independent set, declared after the revised source was frozen.
# None of the combinations, changes in friction, or results are used for tuning.
SEALED_FIXTURES = (
    Fixture("seal_low_drag_short", .96, 2.62, -3.4, 8.2, "E", thrust_lag_s=.105,
            offset_lag_s=.093, rope_damping_ratio=.009),
    Fixture("seal_long_heavy_friction", 6.2, 4.91, 5.7, -5.3, "N", thrust_lag_s=.172,
            thrust_delay_s=.074, offset_lag_s=.255, rope_damping_ratio=.063),
    Fixture("seal_mid_close_anchor", 1.46, 2.58, -6.3, -3.8, "N", thrust_lag_s=.133,
            offset_lag_s=.184, rope_damping_ratio=.042),
    Fixture("seal_oblique_speed_noisy", 4.85, 4.13, -.75, 11.8, "E",
            thrust_lag_s=.181, thrust_delay_s=.043, imu_sigma_mps2=.034,
            rope_damping_ratio=.017),
    Fixture("seal_delayed_tracking", 2.72, 3.56, 5.1, -7.3, "E",
            loaded_offset_lag_s=.385, rope_damping_ratio=.031),
    Fixture("seal_rotor_outside_bank", 2.18, 3.82, -5.4, 4.6, "N",
            loaded_thrust_lag_s=.335, loaded_delay_s=.205, rope_damping_ratio=.014),
    Fixture("seal_mass_excluded", 3.32, 2.28, 6.6, -9.3, "N", offset_lag_s=.22,
            rope_damping_ratio=.035),
)


def plant_config(fixture, *, loaded):
    cfg = physics.Configuration(
        fixture.name, length_m=fixture.rope_m, mass_ratio=fixture.load_kg / BARE_KG,
        thrust_lag_s=fixture.thrust_lag_s, thrust_delay_s=fixture.thrust_delay_s,
        offset_lag_s=fixture.offset_lag_s, model_tau_s=fixture.thrust_lag_s,
        model_delay_s=fixture.thrust_delay_s,
    )
    if loaded:
        return replace(cfg, thrust_lag_s=fixture.loaded_thrust_lag_s or cfg.thrust_lag_s,
                       thrust_delay_s=fixture.loaded_delay_s or cfg.thrust_delay_s,
                       offset_lag_s=fixture.loaded_offset_lag_s or cfg.offset_lag_s)
    return cfg


def calibration(fixture):
    # Prior empty-rig characterization at the frequency from the rope length.
    # Never identify anything from the held-out loaded run.
    cfg = plant_config(fixture, loaded=False)
    period = 2 * math.pi * math.sqrt(fixture.rope_m / physics.G)
    cfg = replace(cfg, period_s=period)
    vm = physics.LuaRuntime(unpack_returned_tuples=True)
    core = physics.SOURCES / "heli_sling_damp.lua"
    if not core.exists():
        core = Path(__file__).with_name("heli_sling_damp.lua")
    damping = vm.execute(core.read_text(encoding="utf8"))
    probe = physics.simulate(vm, damping, physics.load_offset_adapter(vm), cfg,
                             False, phase_measurement=True)
    lead = -probe["phase_deg"]
    return {"period_s": period, "lead_deg": lead, "empty_response_gain": probe["gain"],
            "phase_usable": abs(lead) <= 150 and 0.15 <= probe["gain"] <= 3}


def settings(fixture, mode, calibration):
    lead = calibration["lead_deg"] if calibration["phase_usable"] else -999
    return {"RPM_REF": RPM, "EMPTY": .4, "LOADED": .6, "CAL_KG": 5,
            "LENGTH": fixture.rope_m, "PERIOD": 0,
            "MODEL_K": .83, "TAU": fixture.thrust_lag_s, "DELAY": fixture.thrust_delay_s,
            "GAIN": .25, "VMAX": VMAX, "LEAD_N": lead, "LEAD_E": lead,
            "ADAPT": MODES[mode], "GREF_KG": 2.5, "GHEAVY": .08, "NOISE": .008,
            "MACH_KG": BARE_KG, "DEC_MIN": 0}


class Applet:
    def __init__(self, fixture, mode, cal, source, gating=None):
        self.fixture, self.mode, self.gating = fixture, mode, gating
        self.vm = physics.LuaRuntime(unpack_returned_tuples=True)
        self.vm.execute(MOCKS.read_text(encoding="utf8"))
        self.s = self.vm.globals().s
        self.vm.execute("""
            local original_write = logger.write
            s.claimed = 0
            logger.write = function(self, name, labels, fmt, ...)
                if name == "HSLD" then
                    local fields = {...}
                    local i = 0
                    for label in string.gmatch(labels, "[^,]+") do
                        i = i + 1
                        if label == "Use" and fields[i] == 1 then s.claimed = s.claimed + 1 end
                    end
                end
                return original_write(self, name, labels, fmt, ...)
            end
        """)
        for key, value in settings(fixture, mode, cal).items():
            self.s.params["HSL_" + key] = value
        self.tick, _ = self.vm.execute(source)
        self.rng = random.Random(95031 + sum(map(ord, fixture.name)))
        self.pn = self.pe = self.vn = self.ve = 0.0
        self.peak_p = self.peak_v = 0.0
        self.nonzero = 0
        self.activity = []
        self.timeout_s = None
        self.timeout_zero_ticks = 0

    def __call__(self, time, command, measured, speed):
        noisy = measured + self.rng.gauss(0, self.fixture.imu_sigma_mps2)
        if self.fixture.axis == "E":
            self.step(time, 0, command, 0, noisy, 0, speed)
            return self.pe, self.ve
        self.step(time, command, 0, noisy, 0, speed, 0)
        return self.pn, self.vn

    def step(self, time, cn, ce, an, ae, vn, ve):
        s = self.s
        s.t = round((time + DT) * 1000)
        s.col = .4 + .2 * self.fixture.load_kg / 5
        s.head = RPM
        s.sw = 0 if self.mode == "off" or time < .8 else 2
        if self.gating == "held_high":
            s.sw = 2
        elif self.gating == "switch_during_swing":
            s.sw = 0 if time < ONSET else 2
        elif self.gating == "switch_off" and time >= 13.6:
            s.sw = 0
        elif self.gating == "rpm_dropout" and 13.6 <= time < 14.6:
            s.head = None
        s.cn, s.ce, s.an, s.ae, s.vn, s.ve = cn, ce, an, ae, vn, ve
        writes, previous_messages = len(s.writes), len(s.msgs)
        result = self.tick()
        assert result is not None, [s.msgs[i] for i in range(1, len(s.msgs)+1)]
        self.tick, delay = result
        assert delay == 40
        if len(s.writes) > writes:
            w = s.writes[len(s.writes)]
            self.pn, self.pe, self.vn, self.ve = w.pn, w.pe, w.n, w.e
        p = math.hypot(self.pn, self.pe)
        v = math.hypot(self.vn, self.ve)
        self.peak_p, self.peak_v = max(self.peak_p, p), max(self.peak_v, v)
        self.nonzero += int(v > 1e-6)
        self.activity.append((time, p, v))
        assert p <= .4 + 1e-9 and v <= VMAX + 1e-9
        for i in range(previous_messages+1, len(s.msgs)+1):
            if "fast damping timeout" in s.msgs[i]:
                self.timeout_s = round(time - ONSET, 3)
        if self.timeout_s is not None:
            # The selected test input holds RC high to the end of these runs.
            assert p == 0 and v == 0, (time, p, v)
            self.timeout_zero_ticks += 1


class MotionAxis:
    """One direction of the linear plant; N/E share the Lua vector limiter."""
    def __init__(self, case):
        self.cfg = case
        self.w2 = physics.G / case.length_m
        self.drag = 2 * physics.PENDULUM_DAMPING_RATIO * math.sqrt(self.w2)
        self.times, self.commands = [], []
        self.p = self.v = self.r = self.rd = self.thrust = 0.0
        self.op = self.ov = 0.0
        self.rotor_alpha = -math.expm1(-physics.PHYSICS_DT/case.thrust_lag_s)
        self.offset_alpha = -math.expm1(-physics.PHYSICS_DT/case.offset_lag_s)

    def measure(self, time, force_accel=0.0):
        command = physics.VELOCITY_GAIN * (physics.POSITION_GAIN * (self.op-self.p) + self.ov-self.v)
        measured = self.thrust + self.cfg.mass_ratio * (self.w2*self.r + self.drag*self.rd) + force_accel
        self.times.append(time)
        self.commands.append(command)
        return command, measured, self.v

    def propagate(self, time, p_ref, v_ref, force_accel=None):
        h = physics.PHYSICS_DT
        for j in range(round(DT/h)):
            instant = time + (j+1)*h - self.cfg.thrust_delay_s
            delayed = physics.follow_sample(self.times, self.commands, instant)
            self.thrust += self.rotor_alpha * (self.cfg.thrust_gain*delayed - self.thrust)
            self.op += self.offset_alpha*(p_ref-self.op)
            self.ov += self.offset_alpha*(v_ref-self.ov)
            relative = self.w2*self.r + self.drag*self.rd
            accel = self.thrust + self.cfg.mass_ratio * relative
            if force_accel is not None:
                accel += force_accel(time + (j+1)*h)
            self.rd -= h * (accel + relative)
            self.r += h*self.rd
            self.v += h*accel
            self.p += h*self.v


def cross_swing(fixture, cal, source, mode, gate=None):
    app = Applet(fixture, mode, cal, source, gate)
    cfg = plant_config(fixture, loaded=True)
    n, e = MotionAxis(cfg), MotionAxis(cfg)
    angles = []
    simultaneous = 0
    for i in range(round(END/DT)):
        time = i*DT
        if i == round(ONSET/DT):
            n.r, e.r = cfg.length_m*math.radians(7), cfg.length_m*math.radians(-6)
            n.rd, e.rd = cfg.length_m*math.radians(-6), cfg.length_m*math.radians(-11)
        cn, an, vn = n.measure(time)
        ce, ae, ve = e.measure(time)
        app.step(time, cn, ce, an+app.rng.gauss(0,fixture.imu_sigma_mps2),
                 ae+app.rng.gauss(0,fixture.imu_sigma_mps2), vn, ve)
        if time >= ONSET:
            angles.append(math.degrees(math.hypot(n.r,e.r) / cfg.length_m))
            simultaneous += int(abs(app.ve) > .005 and abs(app.vn) > .005)
        n.propagate(time, app.pn, app.vn)
        e.propagate(time, app.pe, app.ve)
    if mode == "fast":
        assert simultaneous > 5 and app.peak_v > .1999, (simultaneous, app.peak_v)
    if gate:
        assert all(p == 0 and v == 0 for t,p,v in app.activity if t >= 13.6)
    elif mode == "off":
        assert app.nonzero == 0
    else:
        assert app.nonzero > 0
    return {"planar_rms_deg_0_to_8": math.sqrt(statistics.fmean(x*x for x in angles[:round(8/DT)])),
            "simultaneous_cmd_ticks": simultaneous, "peak_vector_speed_mps": app.peak_v,
            "peak_vector_position_m": app.peak_p, "clear_confirmed_if_requested": bool(gate)}


def hover_stress(kind, mode, source, cal, record=None):
    fixture = FIXTURES[0]
    app = Applet(fixture, mode, cal, source)
    cfg = plant_config(fixture, loaded=True)
    n, e = MotionAxis(cfg), MotionAxis(cfg)
    angles, speed_commands = [], []
    peak_vehicle_offset = 0
    def gust(t):
        after = t - ONSET
        if kind == "sustained_periodic_gust" and 0 <= after < 18:
            return .35 * math.sin(2 * math.pi * after / cal["period_s"])
        return math.sin(math.pi * after / .96) if kind == "gust" and 0 <= after < .96 else 0
    def north_force(t):
        return .65 * gust(t)
    def east_force(t):
        return -.34 * gust(t)
    for i in range(round(END/DT)):
        t = DT*i
        cn, an, vn = n.measure(t, north_force(t))
        ce, ae, ve = e.measure(t, east_force(t))
        # Both stressors start with vertical load and zero relative velocity.
        # Bias and noise alter the synthetic IMU only. The gust acts on the airframe.
        biased = kind == "sensor_bias" and ONSET <= t < ONSET+3
        sigma = (.025 if kind == "sensor_bias" else .006) if t >= ONSET else 0
        app.step(t, cn, ce, an + .12*biased + app.rng.gauss(0,sigma),
                 ae - .08*biased + app.rng.gauss(0,sigma), vn, ve)
        if t >= ONSET:
            angles.append(math.degrees(math.hypot(n.r,e.r)/cfg.length_m))
            if record is not None:
                record(t - ONSET, angles[-1])
            speed_commands.append(math.hypot(app.vn,app.ve))
            peak_vehicle_offset = max(peak_vehicle_offset, math.hypot(n.p,e.p))
        n.propagate(t,app.pn,app.vn,north_force)
        e.propagate(t,app.pe,app.ve,east_force)
    outside = [i for i,a in enumerate(angles) if a > 1]
    first_final = outside[-1]+1 if outside else 0
    final = round(first_final*DT,3) if (len(angles)-1-first_final)*DT >= 2 else None
    return {"initial_angle_deg": 0, "initial_rate_deg_s": 0,
            "timeout_after_disturbance_s": app.timeout_s, "zero_ticks_from_timeout": app.timeout_zero_ticks,
            "rms_deg_0_to_8": math.sqrt(statistics.fmean(x*x for x in angles[:round(8/DT)])),
            "peak_angle_deg": max(angles), "final_confirmed_2s_s": final,
            "peak_vector_velocity_command_mps": max(speed_commands),
            "peak_vector_position_command_m": app.peak_p,"peak_airframe_displacement_m":peak_vehicle_offset}


def run(fixture, mode, cal, source, gating=None):
    app = Applet(fixture, mode, cal, source, gating)
    angles = []
    def score(time, angle, pos, speed, velocity_command):
        if time >= ONSET:
            angles.append(angle)
    physics.simulate(None, None, None, plant_config(fixture, loaded=True), active=False,
                     flight_step=app, record=score, initial_angle_rad=math.radians(fixture.angle_deg),
                     initial_rate_rad_s=math.radians(fixture.rate_deg_s),
                     rope_damping_ratio=fixture.rope_damping_ratio)
    last_out = max((i for i, angle in enumerate(angles) if abs(angle) > 1), default=-1)
    sustained = round((last_out + 1) * DT, 3) if last_out + 1 < len(angles) else None
    # Anchor intervals to actual sampled endpoints (50 gaps, 51 samples at 25 Hz).
    final_dwell = (len(angles)-1-(last_out+1))*DT if sustained is not None else 0.0
    streak_start, first_dwell_2s = None, None
    for i,angle in enumerate(angles):
        if abs(angle) > 1:
            streak_start = None
        elif streak_start is None:
            streak_start = i
        elif (i - streak_start) * DT >= 2:
            first_dwell_2s = round(streak_start * DT, 3)
            break
    states = [app.s.msgs[i] for i in range(1, len(app.s.msgs)+1)]
    # Preserve the sequence of distinct actual GCS announcements while avoiding repeated noise toggles.
    messages = list(dict.fromkeys(s for s in states if not s.startswith("HSL mass ")))
    result = {
        "rms_deg_0_to_8": math.sqrt(statistics.fmean(x*x for x in angles[:round(8/DT)])),
        "rms_deg_8_to_24": math.sqrt(statistics.fmean(x*x for x in angles[round(8/DT):round(24/DT)])),
        "end_cycle_peak_deg": max(map(abs, angles[-math.ceil(cal["period_s"]/DT):])),
        "sustained_1deg_s": sustained,
        "first_2s_in_band_s": first_dwell_2s,
        "final_confirmed_2s_s": sustained if final_dwell >= 2 else None,
        "sustained_confirmed_full_cycle": sustained is not None and final_dwell >= cal["period_s"],
        "abs_peak_deg": max(map(abs, angles)), "peak_speed_command_mps": app.peak_v,
        "peak_position_command_m": app.peak_p, "nonzero_command_ticks": app.nonzero,
        "offset_claimed_ticks": app.s.claimed,
        "timeout_after_disturbance_s": app.timeout_s, "zero_ticks_from_timeout": app.timeout_zero_ticks,
        "first_post_onset_cmd_above_0_01mps_s":
            next((round(t - ONSET, 3) for t,p,v in app.activity if t >= ONSET and v > .01), None),
        "messages": messages, "reported_mass_kg_final": app.s.tele.HSkg,
    }
    if gating in {"switch_off", "rpm_dropout"}:
        before = [v for t,p,v in app.activity if ONSET <= t < 13.6]
        after = [(p,v) for t,p,v in app.activity if t >= 13.6]
        assert max(before) > 1e-5, (gating, before, messages)
        assert all(p == 0 and v == 0 for p,v in after), (gating, messages)
    if gating == "held_high" or mode == "off":
        assert app.nonzero == 0
    if gating == "switch_during_swing":
        assert all(p == 0 and v == 0 for t,p,v in app.activity if t < ONSET)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", type=Path)
    parser.add_argument("--case", action="append", choices=[f.name for f in FIXTURES+SEALED_FIXTURES])
    parser.add_argument("--sealed", action="store_true", help="use only the independent second set")
    parser.add_argument("--stress", action="store_true", help="only no-initial-swing disturbance tests")
    parser.add_argument("--baseline-only", action="store_true")
    args = parser.parse_args()
    source = APP.read_text(encoding="utf8")
    modes = ["off", "fixed", "legacy"] if args.baseline_only else list(MODES)
    report = {"source_sha256": hashlib.sha256(APP.read_bytes()).hexdigest(),
              "cohort": "second_sealed" if args.sealed else "original_held_out",
              "model": "single horizontal axis, linear pendulum, lumped rotor response; 25 Hz Lua callback",
              "assumptions": ["Empty transfer and mass/collective relation are ideal calibrations.",
                              "Independent deterministic zero-mean IMU noise acts along the motion axis.",
                              "Noise realization, starting state, and plant match across controller modes.",
                              "Angles and angular velocities enter only the disturbance and scorer.",
                              "A final in-band interval shorter than one geometric period is flagged."],
              "disturbance_time_s": ONSET, "score_duration_s": END-ONSET, "cases": []}
    selected = SEALED_FIXTURES if args.sealed else FIXTURES
    if args.stress:
        selected = ()
        cal = calibration(FIXTURES[0])
        report["cohort"] = "external_disturbance"
        report["model"] = "two linear horizontal pendulum axes coupled by the same Lua vector limiter"
        report["stressors"] = {
            "gust": {"half_sine_duration_s": .96, "airframe_acceleration_NE_mps2": [.65, -.34],
                     "imu_noise_sd_mps2_per_axis": .006},
            "sustained_periodic_gust": {"duration_s": 18, "period_s": cal["period_s"],
                                       "airframe_acceleration_NE_mps2": [.65*.35,-.34*.35],
                                       "imu_noise_sd_mps2_per_axis": .006},
            "sensor_bias": {"bias_duration_s": 3, "imu_bias_NE_mps2": [.12, -.08],
                            "imu_noise_sd_mps2_per_axis": .025, "external_force": 0},
        }
        report["assumptions"] = ["All three tests start in noiseless, motionless hover.",
                                 "The externally applied gust enters aircraft and pendulum dynamics.",
                                 "Noise and bias enter the test applet IMU; inner loop position and velocity are ideal.",
                                 "All modes receive the same seeded N/E IMU noise from disturbance onset."]
        report["stress"] = {kind: {mode: hover_stress(kind,mode,source,cal) for mode in modes}
                            for kind in ("gust","sensor_bias","sustained_periodic_gust")}
        print(json.dumps(report["stress"], indent=2))
    for fixture in selected:
        if args.case and fixture.name not in args.case:
            continue
        cal = calibration(fixture)
        runs = {mode: run(fixture, mode, cal, source) for mode in modes}
        if "fast" in runs and fixture.name == "nominal":
            assert runs["fast"]["nonzero_command_ticks"] > 0, runs["fast"]
            report["gate_cases"] = {
                gate: run(fixture, "fast", cal, source, gating=gate)
                for gate in ("held_high", "switch_off", "rpm_dropout", "switch_during_swing")
            }
            uncommissioned = run(fixture, "fast", {**cal, "phase_usable": False}, source)
            assert uncommissioned["nonzero_command_ticks"] == 0, uncommissioned
            report["gate_cases"]["uncommissioned_phase"] = uncommissioned
            report["guarded_gate_cases"] = {
                gate: run(fixture, "guarded", cal, source, gating=gate)
                for gate in ("held_high", "switch_off", "rpm_dropout", "switch_during_swing")
            }
            blocked = run(fixture, "guarded", {**cal, "phase_usable": False}, source)
            assert blocked["nonzero_command_ticks"] == 0
            report["guarded_gate_cases"]["uncommissioned_phase"] = blocked
            report["cross_swing"] = {label: cross_swing(fixture, cal, source, mode, gate)
                                     for label,mode,gate in (("off","off",None), ("fast","fast",None),
                                                             ("switch_off","fast","switch_off"),
                                                             ("rpm_dropout","fast","rpm_dropout"),
                                                             ("guarded","guarded",None),
                                                             ("guarded_switch_off","guarded","switch_off"),
                                                             ("guarded_rpm_dropout","guarded","rpm_dropout"))}
        report["cases"].append({"fixture": asdict(fixture), "calibration": cal, "runs": runs})
        metrics = [(m, round(r["rms_deg_0_to_8"], 4), r["sustained_1deg_s"],
                    round(r["peak_speed_command_mps"], 4)) for m,r in runs.items()]
        print(fixture.name, metrics)
    if args.json:
        args.json.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n", encoding="utf8")


if __name__ == "__main__":
    main()
