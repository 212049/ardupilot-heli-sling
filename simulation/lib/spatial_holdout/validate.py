"""Flight-callback holdout using a constant-length spatial pendulum and smooth forcing."""

import argparse
import cmath
import hashlib
import json
import math
import random
import statistics
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import fast_validation as flight


DT, H, ONSET, HORIZON = .04, .008, 12., 36.
G, MACHINE = 9.80665, 10.
BASE_HASH = "e36abf05211e669c40e241cc7972c1821bc08725f3e2f4b71844b04eb93e8ddf"
flight.MODES["candidate"] = 3


@dataclass(frozen=True)
class Case:
    name: str
    length: float
    kg: float
    drag: float
    rotor_tau: float
    offset_tau: float
    pulses: tuple  # (body/load, onset after t0, duration, N acceleration, E acceleration)
    accel_noise: float = .009
    vel_noise: float = .007
    loaded_rotor_tau: float | None = None
    bias: bool = False


CASES = (
    Case("short_tip", 1.18, 2.74, .024, .131, .14, (("load",0,.59,1.75,.18),)),
    Case("long_diagonal_tip", 3.48, 4.41, .018, .156, .19, (("load",0,.78,1.12,-1.60),)),
    Case("change_axis", 2.86, 3.02, .030, .123, .18,
         (("load",0,.68,.12,1.74),("load",2.40,.84,-1.83,.08))),
    Case("gust_then_tip", 4.55, 4.72, .052, .155, .205,
         (("body",0,.88,.53,-.29),("load",2.9,.93,.97,1.38)), .025, .019),
    Case("rotor_drift", 1.95, 3.41, .016, .138, .18,
         (("load",0,.66,-1.43,.58),("load",3.05,.72,.89,1.27)),.017,.012,.318),
    Case("body_gust_only", 2.34, 2.93, .026, .163, .162, (("body",0,1.21,-.37,.61),)),
    Case("sensor_only", 3.24, 3.68, .025, .147, .175, (), .042,.033, None, True),
    Case("outside_mass", 2.56, 2.14, .035, .118, .169, (("load",0,.94,1.16,.91),)),
)


def pulse_acceleration(case, t):
    body = np.zeros(2)
    load = np.zeros(3)
    for target, start, width, an, ae in case.pulses:
        q = (t - ONSET - start) / width
        if 0 <= q <= 1:
            shape = .5 - .5*math.cos(2*math.pi*q)
            target_acc = body if target == "body" else load
            target_acc[0] += an*shape
            target_acc[1] += ae*shape
    return body, load


class Rig:
    """Translating constant-altitude pivot, point load on a taut massless rod.

    Rope tension is solved from the length constraint before integrating both
    masses. The two horizontal axes couple through 3-D line inclination and
    tension. The vertical force of the line sets the idealized collective proxy.
    """
    def __init__(self, case, empty=False):
        self.case = case
        self.mass = 0 if empty else case.kg
        self.x = np.zeros(2)
        self.v = np.zeros(2)
        self.u = np.array([0.,0.,1.])  # N/E/down direction from hook to load
        self.w = np.zeros(3)            # du/dt, tangent to sphere
        self.thrust = np.zeros(2)
        tau = case.rotor_tau if empty else (case.loaded_rotor_tau or case.rotor_tau)
        self.rotor_alpha = 1-np.exp(-H/np.array([tau,1.07*tau]))
        self.offset_alpha = 1-np.exp(-H/np.array([case.offset_tau,1.05*case.offset_tau]))
        self.gains = np.array([.83,.83*.96])
        self.p_ref = np.zeros(2)
        self.v_ref = np.zeros(2)
        self.drive = np.zeros(2)
        self.history = []
        self.tension = self.mass*G

    def forces(self, time):
        body, load = pulse_acceleration(self.case,time) if self.mass else (np.zeros(2),np.zeros(3))
        pivot_free = self.thrust + body
        if self.mass == 0:
            return pivot_free, np.zeros(3), 0.
        load[2] += G
        # Linear aerodynamic damping of the swinging load relative to the pivot.
        load -= 2*self.case.drag*math.sqrt(G/self.case.length)*self.case.length*self.w
        projected_free = self.u @ load - self.u[:2] @ pivot_free
        tension = (projected_free + self.case.length*(self.w@self.w)) / (
            1/self.mass + (self.u[:2]@self.u[:2])/MACHINE)
        assert tension > 0, "taut-line assumption violated"
        pivot = pivot_free + tension*self.u[:2]/MACHINE
        relative = load - tension*self.u/self.mass
        relative[:2] -= pivot
        return pivot, relative/self.case.length, tension

    def advance(self, time, p, v, measured_v):
        cmd = 2.4*(.7*(self.p_ref - self.x) + self.v_ref - measured_v)
        self.history.append(cmd)
        i = len(self.history)-1
        d = .062 if self.mass == 0 or self.case.loaded_rotor_tau is None else .151
        for step in range(5):
            epoch = time + step*H
            lag = (d - step*H)/DT
            idx = max(0,i-math.ceil(lag))
            fraction = max(0.,min(1.,i-lag-idx))
            delayed = self.history[idx]*(1-fraction) + self.history[min(idx+1,i)]*fraction
            self.thrust += self.rotor_alpha*(self.gains*delayed-self.thrust)
            self.p_ref += self.offset_alpha*(p-self.p_ref)
            self.v_ref += self.offset_alpha*(v-self.v_ref)
            a, ddu, self.tension = self.forces(epoch)
            self.v += H*a
            self.x += H*self.v
            if self.mass:
                self.w += H*ddu
                self.u += H*self.w
                self.u /= np.linalg.norm(self.u)
                self.w -= (self.w@self.u)*self.u
        self.drive = cmd


def calibrate(case):
    period = 2*math.pi*math.sqrt(case.length/G)
    frequency = 2*math.pi/period
    leads, ratios = [], []
    for axis in (0,1):
        rig = Rig(case, empty=True)
        p = np.zeros(2)
        v = np.zeros(2)
        spectral_command, spectral_velocity = 0j, 0j
        for i in range(math.ceil(9*period/DT)):
            t = i*DT
            u = .05*min(1.,t/period)*math.sin(frequency*t)
            v[axis] = u-.3*p[axis]
            p += DT*v
            if t >= 3*period:
                rotation = cmath.exp(-1j*frequency*t)
                spectral_command += rotation*u
                spectral_velocity += rotation*rig.v[axis]
            rig.advance(t,p,v,rig.v)
        transfer = spectral_velocity/spectral_command
        leads.append(-math.degrees(cmath.phase(transfer)))
        ratios.append(abs(transfer))
    return {"period_s": period,"lead_deg": leads[0],"leads": leads,"gain": ratios,
            "phase_usable": all(abs(v)<=150 for v in leads) and all(.15<=v<=3 for v in ratios)}


def inputs(case, cal, source, mode):
    fixture = flight.Fixture(case.name,case.length,case.kg,0,0,thrust_lag_s=case.rotor_tau,
                             thrust_delay_s=.062,offset_lag_s=case.offset_tau)
    app = flight.Applet(fixture,mode,cal,source)
    app.s.params["HSL_LEAD_E"] = cal["leads"][1] if cal["phase_usable"] else -999
    app.vm.execute("""
        motors.get_throttle = function() return s.hover_collective end
        RPM.get_rpm = function() return s.measured_rpm end
    """)
    return app


def simulate(case, cal, source, mode):
    app = inputs(case,cal,source,mode)
    rig = Rig(case)
    seed = 684921 + sum(ord(c) for c in case.name)
    rng = random.Random(seed)
    nav_noise = np.zeros(2)
    angles, positions, estimated_mass = [],[],[]
    max_taut_error = 0
    for i in range(round((ONSET+HORIZON)/DT)):
        t = i*DT
        a, _, tension = rig.forces(t)
        noises = np.array([rng.gauss(0,1) for _ in range(4)])
        # One-pole colored navigation noise enters both tested callback and inner loop.
        nav_noise = .68*nav_noise + math.sqrt(1-.68**2)*case.vel_noise*noises[2:]
        speed = rig.v + (nav_noise if t>=ONSET else 0)
        imu = a + (case.accel_noise*noises[:2] if t>=ONSET else 0)
        if case.bias and ONSET <= t < ONSET+3.6:
            imu += np.array([.087,-.066])
        app.s.hover_collective = .4+.2*(tension*rig.u[2]/G)/5
        app.s.measured_rpm = 1500+1.8*math.sin(.91*t)
        command = 2.4*(.7*(rig.p_ref-rig.x)+rig.v_ref-speed)
        app.step(t,*command,*imu,*speed)
        if t >= ONSET:
            angle = math.degrees(math.atan2(np.linalg.norm(rig.u[:2]),rig.u[2]))
            angles.append(angle)
            positions.append(float(np.linalg.norm(rig.x)))
            estimated_mass.append(app.s.tele.HSkg)
            max_taut_error = max(max_taut_error,abs(np.linalg.norm(rig.u)-1))
        rig.advance(t,np.array([app.pn,app.pe]),np.array([app.vn,app.ve]),speed)
    assert max_taut_error < 1e-12
    last_cross = max((i for i,a in enumerate(angles) if a>1), default=-1)
    end_disturbance = max((s+d for _,s,d,_,_ in case.pulses), default=3.6 if case.bias else 0)
    index = max(last_cross+1,math.ceil(end_disturbance/DT-1e-9))
    final_band = round(index*DT-end_disturbance,3) if (len(angles)-1-index)*DT>=2 else None
    valid_masses = [x for x in estimated_mass if x is not None and x>=0]
    msgs = list(dict.fromkeys(app.s.msgs[i] for i in range(1,len(app.s.msgs)+1)))
    return {"rms_first8_deg":math.sqrt(statistics.fmean(a*a for a in angles[:round(8/DT)])),
            "peak_deg":max(angles),"final_band_s_after_last_force":final_band,
            "peak_body_displacement_m":max(positions),"peak_speed_cmd_mps":app.peak_v,
            "peak_position_cmd_m":app.peak_p,"nonzero_cmd_ticks":app.nonzero,
            "timeout_after_onset_s": app.timeout_s,
            "claimed_ticks":app.s.claimed,"valid_mass_median_kg":statistics.median(valid_masses) if valid_masses else None,
            "states":[m for m in msgs if not m.startswith("HSL mass ")]}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--candidate", type=Path, help="Use only after candidate algorithm frozen")
    ap.add_argument("--out",type=Path)
    args = ap.parse_args()
    baseline = (HERE/"baseline.lua").read_bytes()
    assert hashlib.sha256(baseline).hexdigest() == BASE_HASH
    sources = {"off": baseline, "fast": baseline}
    if args.candidate:
        sources["candidate"] = args.candidate.read_bytes()
    report = {"hashes":{k:hashlib.sha256(v).hexdigest() for k,v in sources.items()},
              "plan_sha256":hashlib.sha256(json.dumps([asdict(c) for c in CASES]).encode()).hexdigest(),
              "scoring":{"first_rms_s":8,"band_deg":1,"min_terminal_dwell_s":2,
                         "settle_clock":"after the end of the last external forcing",
                         "min_meaningful_rms_change_fraction":.05,"min_meaningful_peak_change_deg":.2,
                         "min_meaningful_settle_change_s":.2,"velocity_cap_mps":.2,"position_cap_m":.4},
              "cases":[]}
    for case in CASES:
        cal = calibrate(case)
        runs = {mode:simulate(case,cal,code.decode(),mode) for mode,code in sources.items()}
        print(case.name,[(m,round(r["rms_first8_deg"],3),round(r["peak_deg"],3),
                           r["final_band_s_after_last_force"],r["nonzero_cmd_ticks"]) for m,r in runs.items()])
        report["cases"].append({"fixture":asdict(case),"calibration":cal,"runs":runs})
    if args.out:
        args.out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf8")


if __name__ == "__main__":
    main()
