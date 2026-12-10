"""Run the released flight Lua against a single-axis hover and sling model."""

import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LIB = HERE / "lib"
sys.path.insert(0, str(LIB))
import closed_loop_synthetic as plant
from plot_sim import angle_metrics, plot_comparison

FLIGHT = plant.SOURCES / "APM" / "scripts" / "heli_sling.lua"
# Synthetic calibration from passive ring-downs and empty-rig phase probes.
# The lagged fixture retains the empty-rig settings after changing rotor dynamics.
CASES = {
    "nominal": plant.Configuration("nominal", mass_ratio=.30, period_s=2.48, phase_deg=99.27177542303147),
    "heavy": plant.Configuration("heavy", mass_ratio=.50, period_s=2.20, phase_deg=112.08412030660328),
    "lagged": plant.Configuration("lagged", mass_ratio=.30, thrust_lag_s=.30, thrust_delay_s=.16,
                                  period_s=2.20, phase_deg=112.08412030660328),
    "lower_boundary": plant.Configuration("lower_boundary", period_s=2.52, phase_deg=97.55503182922631),
}
MODES = {"off": 0, "fixed": 0, "adaptive": 1, "fast": 2, "guarded": 3}


class FlightScript:
    def __init__(self, case, mode):
        self.vm = plant.LuaRuntime(unpack_returned_tuples=True)
        self.vm.execute((LIB / "mocks.lua").read_text(encoding="utf-8"))
        self.vm.execute("""
            local save = logger.write
            function logger:write(name, labels, fmt, ...)
                save(self, name, labels, fmt, ...)
                if name == "HSLA" then s.pid = {...} end
            end
            function poscontrol:get_posvelaccel_offset()
                local w = s.writes[#s.writes]
                if not w then return Vector3f(), Vector3f(), Vector3f() end
                return Vector3f(w.pn, w.pe, w.pd), Vector3f(w.n, w.e, w.d), Vector3f()
            end
            function latest_command()
                local w = s.writes[#s.writes]
                if w then return w.pn, w.n end
                return 0, 0
            end
        """)
        self.state = self.vm.globals().s
        self.latest = self.vm.globals().latest_command
        self.mode = mode
        self.payload = 10 * case.mass_ratio
        self.state.sw = 0
        # Keep the horizontal experiment at constant altitude and head speed.
        # Generate the collective from the same synthetic two-point calibration.
        empty, loaded, calibration_kg = .45, .60, 5.0
        self.state.col = empty + self.payload / calibration_kg * (loaded - empty)
        params = dict(RPM_REF=1600, EMPTY=empty, LOADED=loaded, CAL_KG=calibration_kg,
                      LENGTH=case.length_m, PERIOD=case.period_s, MODEL_K=case.model_gain,
                      TAU=case.model_tau_s, DELAY=case.model_delay_s, LEAD_N=case.phase_deg,
                      LEAD_E=case.phase_deg, GAIN=.25, VMAX=.20,
                      ADAPT=MODES[mode],
                      GREF_KG=2.5, GHEAVY=.08, NOISE=.008, DEC_MIN=0, PROBE=0,
                      MACH_KG=10.0)
        for key, value in params.items():
            self.state.params["HSL_" + key] = value
        self.tick, _ = self.vm.execute(FLIGHT.read_text(encoding="utf-8"))

    def step(self, time, command, measured_accel, speed):
        s = self.state
        s.t = round(1000 * (time + plant.CONTROL_DT))
        s.cn, s.an, s.vn = command, measured_accel, speed
        s.head = 1600 + 2 * math.sin(2 * math.pi * .7 * time)
        s.sw = 2 if self.mode != "off" and time >= 1 else 0
        scheduled = self.tick()
        if not scheduled or scheduled[1] != 40:
            raise RuntimeError(f"Flight script stopped at {time:.2f}s: {s.msgs[len(s.msgs)]}")
        self.tick = scheduled[0]
        return self.latest()


def run_case(case, mode):
    flight = FlightScript(case, mode)
    rows = []

    def record(time, angle, position, speed, offset):
        s = flight.state
        pid = s.pid
        rows.append(dict(case=case.name, mode=mode, t_s=round(time - plant.SWING_ONSET, 2),
                         angle_deg=angle, airframe_n_m=position, airframe_vn_mps=speed,
                         offset_vn_mps=offset, collective=s.col, head_rpm=s.head,
                         estimated_kg=s.tele.HSkg, rc_switch=s.sw,
                         logged_pid_state=pid[1] if pid is not None else None,
                         logged_kp=pid[5] if pid is not None else None))

    plant.simulate(flight.vm, None, None, case, active=mode != "off", flight_step=flight.step, record=record)
    valid_kg = [r["estimated_kg"] for r in rows if r["estimated_kg"] is not None and r["estimated_kg"] >= 0]
    peak_offset = max(abs(r["offset_vn_mps"]) for r in rows)
    assert sum(0 <= r["t_s"] < 24 for r in rows) == 600 and peak_offset <= .200001
    assert valid_kg and abs(statistics.median(valid_kg) - flight.payload) < .001
    if mode == "off":
        assert peak_offset == 0
    else:
        assert peak_offset > 0, (case.name, mode, peak_offset)
    metrics = angle_metrics([(r["t_s"], r["angle_deg"]) for r in rows])
    active = [r["t_s"] for r in rows if r["t_s"] >= 0 and abs(r["offset_vn_mps"]) > 1e-6]
    metrics.update(median_valid_kg=statistics.median(valid_kg), max_offset_mps=peak_offset,
                   first_offset_s=active[0] if active else None,
                   active_offset_s=len(active) * plant.CONTROL_DT,
                   messages=list(flight.state.msgs.values()))
    return rows, metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=HERE / "results", help="Directory to receive the plot and data")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    all_rows, summary = [], {}
    for name, case in CASES.items():
        summary[name] = {}
        for mode in MODES:
            rows, metrics = run_case(case, mode)
            all_rows.extend(rows)
            summary[name][mode] = metrics
            settle = metrics["settle_1deg_s"]
            settled = "unconfirmed" if settle is None else f"{settle:.2f}s"
            print(name, mode, f"0-8s RMS {metrics['rms_deg_0_to_8']:.4f} deg,",
                  f"0-24s RMS {metrics['rms_deg_0_to_24']:.4f} deg, settle {settled}")
    with (args.out / "timeseries.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=all_rows[0])
        writer.writeheader()
        writer.writerows(all_rows)
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False), encoding="utf-8")
    plot_comparison(all_rows, args.out / "swing.png")


if __name__ == "__main__":
    main()
