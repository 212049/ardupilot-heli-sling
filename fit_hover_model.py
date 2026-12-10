"""Fit the empty-hover horizontal response logged by the TradHeli observer."""

import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path
from typing import NamedTuple, Optional


REQUIRED_FIELDS = ("TimeUS", "CN", "CE", "AN", "AE", "SW", "VN", "VE")
MIN_SAMPLES_PER_SPLIT = 25


class FitError(ValueError):
    pass


class Sample(NamedTuple):
    time: float
    command_n: float
    command_e: float
    accel_n: float
    accel_e: float
    speed: float
    rpm: Optional[float]


def parse_sample(values, rpm_value):
    try:
        time_us, command_n, command_e, accel_n, accel_e, switch, vel_n, vel_e = map(float, values)
    except (TypeError, ValueError):
        return None
    if switch != 0 or not all(map(math.isfinite, (time_us, command_n, command_e, accel_n, accel_e, vel_n, vel_e))):
        return None
    try:
        rpm = float(rpm_value)
        if not math.isfinite(rpm) or rpm <= 0:
            rpm = None
    except (TypeError, ValueError):
        rpm = None
    return Sample(time_us * 1e-6, command_n, command_e, accel_n, accel_e, math.hypot(vel_n, vel_e), rpm)


def read_samples(path, require_rpm):
    if path.suffix.lower() == ".bin":
        try:
            from pymavlink import mavutil
        except ImportError as exc:
            raise FitError("Reading .BIN requires pymavlink. A CSV export also works.") from exc
        log = mavutil.mavlink_connection(str(path))
        try:
            while (message := log.recv_match(type="HSLD", blocking=False)) is not None:
                yield parse_sample(
                    (getattr(message, field, None) for field in REQUIRED_FIELDS),
                    getattr(message, "RPM", None),
                )
        finally:
            log.close()
        return

    with path.open(encoding="utf-8-sig", newline="") as source:
        records = csv.DictReader(source)
        headers = {
            header.strip().removeprefix("HSLD."): header
            for header in records.fieldnames or []
        }
        fields = (*REQUIRED_FIELDS, "RPM") if require_rpm else REQUIRED_FIELDS
        missing = [field for field in fields if field not in headers]
        if missing:
            raise FitError("Missing HSLD CSV columns: " + ", ".join(missing))
        for record in records:
            yield parse_sample((record.get(headers[field]) for field in REQUIRED_FIELDS), record.get(headers.get("RPM")))


def contiguous_segments(samples, max_gap, rpm_reference, rpm_tolerance):
    segments = []
    segment = []
    for sample in samples:
        if sample is not None and rpm_reference is not None and (
            sample.rpm is None or abs(sample.rpm - rpm_reference) > rpm_reference * rpm_tolerance
        ):
            sample = None
        if sample is None or (segment and not 0 < sample.time - segment[-1].time <= max_gap):
            if len(segment) > 1:
                segments.append(segment)
            segment = []
        if sample is not None:
            segment.append(sample)
    if len(segment) > 1:
        segments.append(segment)
    if not segments:
        raise FitError("No contiguous HSLD data with SW=0 after gap and RPM filtering.")
    return segments


def split_segments(segments, validation_fraction):
    cutoff = math.floor(sum(map(len, segments)) * (1 - validation_fraction))
    train, validation = [], []
    for segment in segments:
        training = segment[:cutoff]
        if len(training) >= 2:
            train.append(training)
        holdout = segment[cutoff:]
        if len(holdout) >= 2:
            validation.append(holdout)
        cutoff = max(0, cutoff - len(segment))
    return train, validation


def filtered_responses(segments, lag, delay, warmup):
    """Filter the command using the sample times and interpolate the delayed input."""
    north, east = [], []
    for segment in segments:
        first = segment[0]
        filtered_n, filtered_e = first.command_n, first.command_e
        delayed_index = 0
        last_time = first.time
        for sample in segment[1:]:
            delayed_time = sample.time - delay
            while delayed_index + 1 < len(segment) - 1 and segment[delayed_index + 1].time < delayed_time:
                delayed_index += 1
            before = segment[delayed_index]
            after = segment[delayed_index + 1]
            fraction = max(0, min(1, (delayed_time - before.time) / (after.time - before.time)))
            command_n = before.command_n + fraction * (after.command_n - before.command_n)
            command_e = before.command_e + fraction * (after.command_e - before.command_e)
            dt = sample.time - last_time
            alpha = -math.expm1(-dt / lag) if lag > 0 else 1
            filtered_n += alpha * (command_n - filtered_n)
            filtered_e += alpha * (command_e - filtered_e)
            last_time = sample.time
            if sample.time - first.time >= warmup:
                north.append((filtered_n, sample.accel_n))
                east.append((filtered_e, sample.accel_e))
    return north, east


def fit_linear(responses):
    """Fit one gain across both axes and one bias per axis from training data."""
    means = [
        (statistics.fmean(value[0] for value in axis), statistics.fmean(value[1] for value in axis))
        for axis in responses
    ]
    variance = sum((u - mean_u) ** 2 for axis, (mean_u, _) in zip(responses, means) for u, _ in axis)
    covariance = sum(
        (u - mean_u) * (a - mean_a)
        for axis, (mean_u, mean_a) in zip(responses, means)
        for u, a in axis
    )
    if variance <= 1e-12 or covariance <= 0:
        return None
    gain = covariance / variance
    biases = [mean_a - gain * mean_u for mean_u, mean_a in means]
    error_sum = sum((a - gain * u - bias) ** 2 for axis, bias in zip(responses, biases) for u, a in axis)
    if not all(map(math.isfinite, (gain, error_sum, *biases))):
        return None
    return error_sum, gain, biases


def grid_values(maximum, center=None, radius=None):
    if maximum == 0:
        return [0]
    if center is None:
        return [maximum * index / 8 for index in range(9)]
    return sorted({min(maximum, max(0, center + radius * index / 2)) for index in range(-2, 3)})


def fit_dynamics(train, max_lag, max_delay, warmup):
    best = None
    lag_radius = max_lag / 8
    delay_radius = max_delay / 8
    for refinement in range(4):
        lags = grid_values(max_lag, best[1] if refinement else None, lag_radius)
        delays = grid_values(max_delay, best[2] if refinement else None, delay_radius)
        for delay in delays:
            for lag in lags:
                responses = filtered_responses(train, lag, delay, warmup)
                coefficients = fit_linear(responses)
                if coefficients is None:
                    continue
                error_sum, gain, biases = coefficients
                if best is None or error_sum < best[0]:
                    best = (error_sum, lag, delay, gain, biases)
        if best is None:
            raise FitError("Training data do not identify a positive horizontal response gain.")
        if refinement > 0:
            lag_radius /= 4
            delay_radius /= 4
    return best


def usable_samples(segments, warmup):
    return [sample for segment in segments for sample in segment[1:] if sample.time - segment[0].time >= warmup]


def verify_signal(samples, min_excitation, description):
    if len(samples) < MIN_SAMPLES_PER_SPLIT:
        raise FitError(f"Too few {description} samples after gap and filter warmup cuts.")
    for axis, field in (("N", "command_n"), ("E", "command_e")):
        excitation = statistics.pstdev(getattr(sample, field) for sample in samples)
        if excitation < min_excitation:
            raise FitError(f"{description.capitalize()} {axis} command has insufficient excitation ({excitation:.4g} m/s^2).")


def score_responses(responses, gain, biases):
    scores = {}
    for axis, values, bias in zip(("north", "east"), responses, biases):
        mean_accel = statistics.fmean(a for _, a in values)
        squared_error = sum((a - gain * command - bias) ** 2 for command, a in values)
        squared_deviation = sum((a - mean_accel) ** 2 for _, a in values)
        scores[axis] = {
            "rmse_mps2": math.sqrt(squared_error / len(values)),
            "r2": 1 - squared_error / squared_deviation if squared_deviation > 1e-12 else None,
        }
    return scores


def report_split(samples, fit):
    rotor_speeds = [sample.rpm for sample in samples if sample.rpm is not None]
    return {
        "samples": len(samples),
        "fit": fit,
        "command_range_mps2": {
            "north": [min(sample.command_n for sample in samples), max(sample.command_n for sample in samples)],
            "east": [min(sample.command_e for sample in samples), max(sample.command_e for sample in samples)],
        },
        "observed_horizontal_speed_range_mps": [min(sample.speed for sample in samples), max(sample.speed for sample in samples)],
        "observed_rpm_range": [min(rotor_speeds), max(rotor_speeds)] if rotor_speeds else None,
    }


def calibrate(args):
    segment_options = (args.max_gap_s, args.rpm_reference, args.rpm_tolerance)
    require_rpm = args.rpm_reference is not None
    segments = contiguous_segments(read_samples(args.log, require_rpm), *segment_options)
    if args.validation is None:
        train, validation = split_segments(segments, args.validation_fraction)
    else:
        if args.log.samefile(args.validation):
            raise FitError("Provide a different validation log, or omit --validation for a chronological holdout.")
        train = segments
        validation = contiguous_segments(read_samples(args.validation, require_rpm), *segment_options)

    # Every candidate is scored on identical samples, after its transient settles.
    warmup = args.max_delay_s + 4 * args.max_lag_s
    train_samples = usable_samples(train, warmup)
    validation_samples = usable_samples(validation, warmup)
    verify_signal(train_samples, args.min_excitation, "training")
    verify_signal(validation_samples, args.min_excitation, "validation")
    _, lag, delay, gain, biases = fit_dynamics(train, args.max_lag_s, args.max_delay_s, warmup)
    if not (0.05 <= gain <= 3 and 0 <= lag <= 0.8 and 0 <= delay <= 0.3):
        raise FitError(f"Best fit exceeds runtime bounds (gain={gain:.5f}, lag={lag:.5f} s, delay={delay:.5f} s).")
    if lag >= args.max_lag_s or (args.max_delay_s > 0 and delay >= args.max_delay_s):
        raise FitError("Best lag or delay reached the search limit. Recheck the log and fit range.")

    training_fit = score_responses(filtered_responses(train, lag, delay, warmup), gain, biases)
    validation_fit = score_responses(filtered_responses(validation, lag, delay, warmup), gain, biases)
    for axis, score in validation_fit.items():
        if score["r2"] is None or score["r2"] < args.min_validation_r2:
            raise FitError(f"Validation failed on the {axis} axis (R^2={score['r2']}); no calibration reported.")

    return {
        "parameters": {"HSL_MODEL_K": gain, "HSL_TAU": lag, "HSL_DELAY": delay},
        "bias_n_mps2": biases[0],
        "bias_e_mps2": biases[1],
        "training": report_split(train_samples, training_fit),
        "validation": report_split(validation_samples, validation_fit),
        "limits": {
            "max_gap_s": args.max_gap_s,
            "warmup_discard_s_per_segment": warmup,
            "rpm_reference": args.rpm_reference,
            "rpm_tolerance_fraction": args.rpm_tolerance if require_rpm else None,
            "description": (
                "Use for the calibrated aircraft near empty hover, at comparable head speed and collective. "
                "Validate loaded behavior separately. Stay within the tested command range and flight conditions."
            ),
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="HSLD CSV or DataFlash BIN from empty-hover excitation with SW=0")
    parser.add_argument("--validation", type=Path, help="Independent validation log; defaults to chronological holdout")
    parser.add_argument("--validation-fraction", type=float, default=0.3)
    parser.add_argument("--max-gap-s", type=float, default=0.25)
    parser.add_argument("--max-lag-s", type=float, default=0.8)
    parser.add_argument("--max-delay-s", type=float, default=0.3)
    parser.add_argument("--min-excitation", type=float, default=0.03, help="Minimum command standard deviation per axis, m/s^2")
    parser.add_argument("--min-validation-r2", type=float, default=0.5)
    parser.add_argument("--rpm-reference", type=float, help="Use only rows near this measured head RPM")
    parser.add_argument("--rpm-tolerance", type=float, default=0.03, help="Allowed fractional RPM deviation when filtering")
    args = parser.parse_args()
    bounds = (
        args.validation_fraction, args.max_gap_s, args.max_lag_s, args.max_delay_s,
        args.min_excitation, args.min_validation_r2, args.rpm_tolerance,
    )
    if not all(map(math.isfinite, bounds)) or not (
        0 < args.validation_fraction < 1
        and args.max_gap_s > 0
        and args.max_lag_s > 0
        and args.max_delay_s >= 0
        and args.min_excitation > 0
        and 0 <= args.min_validation_r2 < 1
        and 0 < args.rpm_tolerance < 1
        and (args.rpm_reference is None or math.isfinite(args.rpm_reference) and args.rpm_reference > 0)
    ):
        parser.error("Fit bounds must be finite and nonnegative, with positive gap/lag/excitation and fractions in 0-1.")

    try:
        print(json.dumps(calibrate(args), indent=2, allow_nan=False))
    except (FitError, OSError, UnicodeError, csv.Error) as exc:
        print(f"Fit error: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
