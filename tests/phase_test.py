import csv
import importlib.util
import math
from pathlib import Path
import random
import struct
import subprocess
import sys


here = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
app = here.parent / "fit_phase.py"
spec = importlib.util.spec_from_file_location("phase", app)
phase = importlib.util.module_from_spec(spec)
spec.loader.exec_module(phase)
out = here / "phase_data"
out.mkdir(exist_ok=True)
hz = .55


def samples(axis, lag, gain=.7, cross=.04, jitter=0):
    rng = random.Random(axis)
    rows = []
    t = 0
    while t < 8/hz:
        a = 2*math.pi*hz*t
        u = .05*min(1, hz*t)*math.sin(a)
        y = .05*gain*math.sin(a-math.radians(lag)) + rng.gauss(0,jitter)
        n,e = (y,.05*cross*math.cos(a)) if axis == 0 else (.05*cross*math.cos(a),y)
        rows.append([round((t+100)*1e6), axis, u, n+.05, e-.06, hz, 1500])
        t += .04 + rng.uniform(-.001,.001)
    return rows


def write_csv(name, rows):
    path = out / name
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(phase.FIELDS)
        w.writerows(rows)
    return path


def write_bin(name, rows):
    path = out / name
    header = bytes.fromhex("A395")
    fmt = struct.Struct("<QBfffff")
    with path.open("wb") as f:
        def define(ident, length, name, sig, labels):
            f.write(header+bytes([128])+struct.pack("<BB4s16s64s", ident,length,name,sig,labels))
        define(128, 89, b"FMT", b"BBnNZ", b"Type,Length,Name,Format,Columns")
        define(201, fmt.size+3, b"HSLP", b"QBfffff", b"TimeUS,Axis,U,VN,VE,Hz,RPM")
        for row in rows:
            f.write(header+bytes([201])+fmt.pack(*row))
    return path


n = write_bin("north.BIN", samples(0, 110, jitter=.0005))
e = write_csv("east.csv", samples(1, 65, jitter=.0005))
result = subprocess.run([sys.executable,str(app),str(n),str(e),"--period",str(1/hz),
                         "--rpm-reference","1500"], capture_output=True, text=True)
assert result.returncode == 0, result.stderr
print(result.stdout, end="")
for path, axis, lag in ((n,0,110),(e,1,65)):
    measured = phase.fit_axis(path, axis, hz, 1500)[0]
    assert abs(lag-measured) < .6
for name, rows in (
    ("gain", samples(0, 60, gain=.07)),
    ("phase", samples(0, 165)), ("cross", samples(0, 60, cross=.7)),
    ("snr", samples(0, 60, jitter=.1)),
    ("short", samples(0, 60)[:100]),
    ("gap", samples(0, 60)[:130]+samples(0,60)[160:]),
):
    try:
        phase.fit_axis(write_csv(name+".csv",rows), 0, hz, 1500)
    except phase.FitError:
        pass
    else:
        raise AssertionError(name)
print("phase calibrator passed positive and six reject cases")
