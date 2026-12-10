"""Check the packaged applet's static limits and exercise its Lua VM budget."""

import argparse
import hashlib
import json
import math
import re
import struct
import sys
from pathlib import Path
from zipfile import ZipFile

LIB = Path(__file__).resolve().parents[1] / "simulation/lib"
sys.path.insert(0, str(LIB))
import closed_loop_synthetic as plant


MOCK = LIB / "mocks.lua"
APP = plant.SOURCES / "APM/scripts/heli_sling.lua"


def static_limits(source):
    key, prefix = re.search(r'local key, prefix = (\d+), "([^"]+)"', source).groups()
    settings = re.search(r"local settings\s*=\s*\{(.*?)\n\}", source, re.S).group(1)
    names = [prefix + field for field in re.findall(r'\{"([^"]+)"\s*,', settings)]
    assert 0 <= int(key) <= 200
    assert 1 <= len(names) <= 63 and len(set(names)) == len(names)
    assert all(len(name.encode("ascii")) <= 16 for name in names)
    logger_fields = []
    for message, fields, fmt in re.findall(r'logger:write\("([^"]+)",\s*"([^"]+)",\s*"([^"]+)"', source):
        assert len(message) <= 4 and len(fields) < 58 and len(fmt) < 16
        assert fields.count(",") + 1 == len(fmt)
        logger_fields.append({"message": message, "fields": len(fmt)})
    return {
        "parameter_count": len(names),
        "parameter_key": int(key),
        "longest_parameter_bytes": max(map(len, names)),
        "longest_parameters": [name for name in names if len(name) == max(map(len, names))],
        "logger_messages": logger_fields,
    }


def profile(source, mode, timing, *, length=2.0, low_until=.8):
    vm = plant.LuaRuntime(unpack_returned_tuples=True)
    vm.execute(MOCK.read_text(encoding="utf-8"))
    state = vm.globals().s
    params = {
        "RPM_REF": 1500, "EMPTY": .4, "LOADED": .6, "CAL_KG": 5, "LENGTH": length,
        "PERIOD": 0, "MODEL_K": .83, "TAU": .14, "DELAY": .06, "GAIN": .25, "VMAX": .2,
        "LEAD_N": 85, "LEAD_E": 85, "ADAPT": mode, "GREF_KG": 2.5, "GHEAVY": .08,
        "NOISE": .008, "MACH_KG": 10, "DEC_MIN": 0,
    }
    if timing != "nominal":
        params.update(TAU=.8, DELAY=.3)
    for key, value in params.items():
        state.params["HSL_" + key] = value
    setup, profile_tick, reset_logs, heap_kib = vm.execute("""
        local ticks = 0
        local function count() ticks = ticks + 1 end
        local function profile_call(f)
            ticks = 0
            debug.sethook(count, "", 8)
            local next_f, interval = f()
            debug.sethook()
            return next_f, interval, ticks * 8
        end
        return function() return profile_call(assert(load(audit_source, "@app"))) end,
            profile_call,
            function() s.writes = {}; s.msgs = {}; s.lastlog = nil end,
            function(run_gc)
                if run_gc then collectgarbage("collect") end
                return collectgarbage("count")
            end
    """)
    harness = heap_kib(True)
    vm.globals().audit_source = source
    before = heap_kib(True)
    callback, delay, startup = setup()
    vm.globals().audit_source = None
    loaded = heap_kib(True)
    instruction_counts = []
    max_callback_heap = loaded
    max_retained_heap = loaded
    max_offset = 0.0
    offset_digest = hashlib.sha256()
    messages = set()
    now_ms = index = 0
    while now_ms < 80000:
        t = now_ms * .001
        if timing in ("nominal", "max-delay-25hz"):
            interval_ms = 40
        elif timing == "delay":
            interval_ms = 5
        else:
            interval_ms = 120 if index % 200 == 199 else 5
        now_ms += interval_ms
        index += 1
        state.t = now_ms
        state.col, state.head = .52, 1500
        state.sw = 0 if t < low_until else 2
        angle = (2 * math.pi * .352 if length == 2 else math.sqrt(9.80665 / length)) * t
        active = 12 <= t < 60
        state.an = (.12 * math.sin(angle) if active else 0)
        state.ae = (.04 * math.cos(angle) if active else 0)
        state.cn = (.04 * math.cos(angle + .4) if active else 0)
        state.ce = (.03 * math.sin(angle - .2) if active else 0)
        state.vn = (.05 * math.cos(angle + .2) if active else 0)
        state.ve = (.03 * math.sin(angle + .5) if active else 0)
        callback, delay, instructions = profile_tick(callback)
        assert callback is not None and delay == 40, list(state.msgs.values())
        instruction_counts.append(instructions)
        max_callback_heap = max(max_callback_heap, heap_kib(False))
        for row in state.writes.values():
            max_offset = max(max_offset, math.hypot(row.n, row.e))
            offset_digest.update(struct.pack("!Idd", now_ms, row.n, row.e))
        messages.update(state.msgs.values())
        reset_logs()
        # AP_Scripting performs a full collection after each scheduled callback.
        max_retained_heap = max(max_retained_heap, heap_kib(True))
    final = heap_kib(True)
    return {
        "mode": mode,
        "timing": timing,
        "callbacks": index,
        "configured_tau_delay_s": [params["TAU"], params["DELAY"]],
        "startup_lua_instructions_quantized_to_8": startup,
        "max_callback_lua_instructions_quantized_to_8": max(instruction_counts),
        "max_mock_offset_mps": max_offset,
        "offset_time_series_sha256": offset_digest.hexdigest(),
        "desktop_vm_heap_kib": {
            "mock_harness": harness,
            "before_load_with_source": before,
            "loaded_gc": loaded,
            "max_post_callback_before_gc": max_callback_heap,
            "max_after_callback_gc": max_retained_heap,
            "final_gc": final,
        },
        "mock_gcs_messages": sorted(messages),
        "limits": "Lua-level mocked path. Native bindings, storage, scheduler jitter and exact H7 heap allocation are not measured.",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", type=int, default=2)
    parser.add_argument("--timing", choices=("nominal", "max-delay-25hz", "delay", "batch-prune"), default="nominal")
    parser.add_argument("--length", type=float, default=2.0)
    parser.add_argument("--low-until", type=float, default=.8)
    parser.add_argument("--archive", action="store_true", help="require current release ZIP members and profile the applet from the ZIP")
    args = parser.parse_args()
    if args.archive:
        members = {"APM/scripts/heli_sling.lua", "LICENSE", "README_zh.md", "fit_hover_model.py", "fit_phase.py"}
        with ZipFile(plant.SOURCES / "dist/H7_Heli_Sling.zip") as archive:
            assert not archive.testzip(), "release ZIP failed integrity check"
            assert {member.filename for member in archive.infolist() if not member.is_dir()} == members
            for member in sorted(members):
                assert archive.read(member) == (plant.SOURCES / member).read_bytes(), f"stale ZIP member: {member}"
            source = archive.read("APM/scripts/heli_sling.lua").decode("utf-8")
    else:
        source = APP.read_text(encoding="utf-8")
    runtime = profile(source, args.mode, args.timing, length=args.length, low_until=args.low_until)
    print(json.dumps({"static": static_limits(source), "runtime": runtime}, indent=2))


if __name__ == "__main__":
    main()
