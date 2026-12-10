"""Velocity-feedback latency sensitivity, separate from the eight frozen cases."""

import argparse
import contextlib
import hashlib
import json
import math
from pathlib import Path
from unittest.mock import patch

import numpy as np
import validate as holdout


class Delay:
    def __init__(self, seconds):
        self.steps = seconds / holdout.DT
        self.history = []

    def sample(self, vector):
        self.history.append(np.asarray(vector).copy())
        index = max(0., len(self.history)-1-self.steps)
        low = math.floor(index)
        high = min(low+1, len(self.history)-1)
        fraction = index-low
        return (1-fraction)*self.history[low] + fraction*self.history[high]


@contextlib.contextmanager
def delayed_navigation(lag):
    """Both actual inner-loop command and script see the same delayed nav estimate."""
    class DelayedRig(holdout.Rig):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.speed_history = Delay(lag)

        def advance(self, time, p, v, measured_v):
            super().advance(time, p, v, self.speed_history.sample(measured_v))

    class DelayedApplet(holdout.flight.Applet):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.speed_history = Delay(lag)

        def step(self, time, cn, ce, an, ae, vn, ve):
            previous = np.array([vn, ve])
            delayed = self.speed_history.sample(previous)
            target = np.array([cn, ce]) + 2.4*(previous-delayed)
            super().step(time, *target, an, ae, *delayed)

    with patch.object(holdout, "Rig", DelayedRig), patch.object(holdout.flight, "Applet", DelayedApplet):
        yield


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate",required=True,type=Path)
    parser.add_argument("--out",type=Path)
    args=parser.parse_args()
    old=(holdout.HERE/"baseline.lua").read_bytes()
    new=args.candidate.read_bytes()
    assert hashlib.sha256(old).hexdigest()==holdout.BASE_HASH
    files={"off":old,"fast":old,"candidate":new}
    result={"hashes":{k:hashlib.sha256(v).hexdigest() for k,v in files.items()},
            "velocity_delay":"shared by inner loop and Lua after the original empty calibration",
            "latencies_s":[0,.1,.2,.3], "cases":[]}
    for c in holdout.CASES:
        if c.name not in ("body_gust_only","short_tip"):
            continue
        cal=holdout.calibrate(c)
        by_lag=[]
        for lag in result["latencies_s"]:
            with delayed_navigation(lag):
                runs={mode:holdout.simulate(c,cal,code.decode(),mode) for mode,code in files.items()}
            print(c.name,lag,[(m,round(x["rms_first8_deg"],3),round(x["peak_deg"],3),
                               x["final_band_s_after_last_force"]) for m,x in runs.items()])
            by_lag.append({"lag_s":lag,"runs":runs})
        result["cases"].append({"name":c.name,"by_lag":by_lag})
    if args.out:
        args.out.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n",encoding="utf8")


if __name__ == "__main__":
    main()
