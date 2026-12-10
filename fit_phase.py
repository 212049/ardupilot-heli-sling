"""Estimate HSL_LEAD_N/E from two empty-hover HSLP sine-response recordings."""

import argparse
import cmath
import csv
import math
import statistics
import sys
from pathlib import Path
from typing import NamedTuple


FIELDS = ("TimeUS", "Axis", "U", "VN", "VE", "Hz", "RPM")


class FitError(ValueError):
    pass


class Row(NamedTuple):
    time: float
    axis: float
    command: float
    north: float
    east: float
    hz: float
    rpm: float


def read_rows(path):
    if path.suffix.lower() == ".bin":
        try:
            from pymavlink import mavutil
        except ImportError as exc:
            raise FitError("Reading a .BIN requires pymavlink. CSV needs only Python.") from exc
        log = mavutil.mavlink_connection(str(path))
        try:
            while (msg := log.recv_match(type="HSLP", blocking=False)) is not None:
                yield [getattr(msg, key, None) for key in FIELDS]
        finally:
            log.close()
    else:
        with path.open(encoding="utf-8-sig", newline="") as source:
            reader = csv.DictReader(source)
            names = {name.strip().removeprefix("HSLP."): name for name in reader.fieldnames or []}
            missing = [key for key in FIELDS if key not in names]
            if missing:
                raise FitError("Missing HSLP columns: " + ", ".join(missing))
            for row in reader:
                yield [row[names[key]] for key in FIELDS]


def last_run(path, axis):
    # Keep one uninterrupted excitation. Never combine segments across a switch-off.
    rows = []
    other_axis = False
    for values in read_rows(path):
        try:
            stamp, idx, command, vn, ve, hz, rpm = map(float, values)
        except (TypeError, ValueError) as exc:
            raise FitError(f"{path.name}: nonnumeric HSLP sample") from exc
        if idx != axis:
            other_axis = True
            continue
        t = stamp * 1e-6
        if not all(map(math.isfinite, (t, command, vn, ve, hz, rpm))) or min(hz, rpm) <= 0:
            raise FitError(f"{path.name}: invalid measurement or missing RPM")
        if other_axis or (rows and not 0 < t - rows[-1].time <= 0.12):
            rows.clear()
        rows.append(Row(t, idx, command, vn, ve, hz, rpm))
        other_axis = False
    if len(rows) < 10:
        raise FitError(f"{path.name}: insufficient uninterrupted HSLP samples for axis {axis}")
    return rows


def harmonic_fit(times, values, hz):
    # Least squares at the injected frequency with an unrestricted DC offset.
    angles = [2 * math.pi * hz * (t-times[0]) for t in times]
    cosines = [math.cos(x) for x in angles]
    sines = [math.sin(x) for x in angles]
    c0, s0, y0 = map(statistics.fmean, (cosines, sines, values))
    cc = ss = cs = cy = sy = variance = 0.0
    for c, s, y in zip(cosines, sines, values):
        c, s, y = c-c0, s-s0, y-y0
        cc += c*c
        ss += s*s
        cs += c*s
        cy += c*y
        sy += s*y
        variance += y*y
    determinant = cc*ss - cs*cs
    if determinant <= 1e-6:
        raise FitError("Insufficient independent sine phases")
    cosine_amp = (ss*cy - cs*sy) / determinant
    sine_amp = (cc*sy - cs*cy) / determinant
    r2 = (cosine_amp*cy + sine_amp*sy) / variance if variance > 1e-12 else 0
    return complex(cosine_amp, -sine_amp), r2


def response(rows, hz, axis):
    times = [r.time for r in rows]
    u, input_r2 = harmonic_fit(times, [r.command for r in rows], hz)
    if abs(u) < .01 or input_r2 < .95:
        raise FitError("Unclear injected sinusoid (amplitude < 0.01 m/s or input R2 < 0.95)")
    n, nr2 = harmonic_fit(times, [r.north for r in rows], hz)
    e, er2 = harmonic_fit(times, [r.east for r in rows], hz)
    main, cross, output_r2 = (n, e, nr2) if axis == 0 else (e, n, er2)
    if not .15 <= abs(main/u) <= 3 or output_r2 < .65:
        raise FitError("Weak or inconsistent measured response (gain outside 0.15-3 or output R2 < 0.65)")
    if abs(cross) > .4*abs(main):
        raise FitError("Cross-axis response exceeds 40% of the driven-axis response")
    # If the airframe response lags U by theta, V/U has phase -theta.
    return -math.degrees(cmath.phase(main/u)), abs(main/u), output_r2


def fit_axis(path, axis, frequency, rpm_ref):
    rows = last_run(path, axis)
    hz = statistics.median(r.hz for r in rows)
    rpm = statistics.median(r.rpm for r in rows)
    if any(abs(r.hz/hz-1) > .002 or abs(r.rpm/rpm-1) > .03 for r in rows):
        raise FitError("Frequency or head RPM changed during excitation")
    if frequency is not None and abs(hz/frequency-1) > .015:
        raise FitError("HSLP frequency does not match the supplied cable length or period")
    if rpm_ref is not None and abs(rpm/rpm_ref-1) > .03:
        raise FitError("Measured head RPM differs by more than 3% from reference")
    dt = statistics.median(b.time-a.time for a,b in zip(rows, rows[1:]))
    if dt*hz > 1/12:
        raise FitError("Less than 12 samples per cycle")
    warm_end = rows[0].time + 2/hz
    rows = [r for r in rows if r.time >= warm_end - .5*dt]
    if len(rows) < 4 or (rows[-1].time - rows[0].time + dt)*hz < 3-1e-6:
        raise FitError("Need at least three continuous cycles after the first two warm-up cycles")
    lead, gain, r2 = response(rows, hz, axis)
    half = len(rows)//2
    early = response(rows[:half], hz, axis)[0]
    late = response(rows[half:], hz, axis)[0]
    if abs(math.remainder(early-late, 360)) > 25:
        raise FitError("Phase drift between the first and second halves exceeds 25 degrees")
    if abs(lead) > 150:
        raise FitError(f"Measured phase {lead:.1f} deg falls outside the supported range (-150 to 150 deg)")
    return lead, gain, r2, hz, rpm


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("north", type=Path, help="HSLP CSV or BIN containing the north-axis run (Axis=0)")
    parser.add_argument("east", type=Path, help="HSLP CSV or BIN containing the east-axis run (Axis=1)")
    scale = parser.add_mutually_exclusive_group()
    scale.add_argument("--length", type=float, help="Verify excitation frequency against cable length in metres")
    scale.add_argument("--period", type=float, help="Verify against the HSL_PERIOD override in seconds")
    parser.add_argument("--rpm-reference", type=float, help="Verify measured head speed against the hover reference RPM")
    args = parser.parse_args()
    if any(x is not None and (not math.isfinite(x) or x <= 0) for x in (args.length, args.period, args.rpm_reference)):
        parser.error("Reference RPM, cable length and period must be positive finite numbers")
    frequency = None
    if args.length:
        frequency = math.sqrt(9.80665/args.length)/(2*math.pi)
    if args.period:
        frequency = 1/args.period
    try:
        results = [fit_axis(path, axis, frequency, args.rpm_reference)
                   for axis,path in enumerate((args.north,args.east))]
        n,e = results
        if abs(n[3]/e[3]-1) > .01 or abs(n[4]/e[4]-1) > .03:
            raise FitError("North/east runs have inconsistent excitation frequencies or head RPM")
        if abs(n[0]-e[0]) > 60:
            raise FitError("North/east phase differs by more than 60 degrees. Review the axes and repeat the calibration.")
    except (FitError, OSError, UnicodeError, csv.Error) as exc:
        print(f"Phase calibration failed: {exc}", file=sys.stderr)
        return 2
    for axis,(lead,gain,r2,hz,rpm) in zip(("N","E"),results):
        print(f"HSL_LEAD_{axis} = {lead:.2f}   (degrees, gain={gain:.2f}, R2={r2:.2f}, {hz:.3f} Hz, {rpm:.0f} RPM)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
