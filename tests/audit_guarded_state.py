"""Check low/middle observe-only, offset ownership, and fault latching in mode 3."""

import json
import math

import audit_fast_lua as audit


class Replay:
    def __init__(self, source):
        self.vm = audit.plant.LuaRuntime(unpack_returned_tuples=True)
        self.vm.execute(audit.MOCK.read_text(encoding="utf-8"))
        self.vm.execute("""
            local ordinary = poscontrol.get_posvelaccel_offset
            poscontrol.get_posvelaccel_offset = function(self)
                if s.occupied then return Vector3f(.1,0,0), Vector3f(), Vector3f() end
                return ordinary(self)
            end
        """)
        self.s = self.vm.globals().s
        for key, value in dict(ADAPT=3, RPM_REF=1500, EMPTY=.4, LOADED=.6, CAL_KG=5,
                LENGTH=2, MODEL_K=.83, TAU=.14, DELAY=.06, GAIN=.25, VMAX=.2,
                LEAD_N=85, LEAD_E=85, GREF_KG=2.5, GHEAVY=.08, NOISE=.008, MACH_KG=10).items():
            self.s.params["HSL_" + key] = value
        self.tick, _ = self.vm.execute(source)
        self.s.col, self.s.head = .52, 1500

    def step(self, count=1, sw=2, interval_ms=40):
        self.s.sw = sw
        writes = []
        for _ in range(count):
            self.s.t += interval_ms
            phase = 2.21 * self.s.t / 1000
            self.s.an, self.s.ae = .22 * math.sin(phase), .05 * math.cos(phase)
            self.s.vn, self.s.ve = .12 * math.sin(phase - .7), .05 * math.cos(phase - .2)
            self.s.cn, self.s.ce = .05 * math.cos(phase), .02 * math.sin(phase)
            start = len(self.s.writes)
            self.tick, schedule = self.tick()
            assert schedule == 40
            for i in range(start + 1, len(self.s.writes) + 1):
                write = self.s.writes[i]
                writes.append((write.n, write.e, write.pn, write.pe))
        return writes


def active_replay(source):
    replay = Replay(source)
    assert replay.step(300, sw=0) == [], "low switch wrote an offset while observing"
    assert peak(replay.step(15)) > 0, "qualified high did not use warmed observer"
    return replay


def peak(writes):
    return max((math.hypot(n, e) for n, e, _, _ in writes), default=0)


def main():
    source = audit.APP.read_text(encoding="utf-8")
    active = active_replay(source)
    assert active.step(10, sw=1) == [(0, 0, 0, 0)], "middle switch did not release exactly once"

    occupied = Replay(source)
    occupied.s.occupied = True
    assert occupied.step(300, sw=0) == [] and occupied.step(15) == []
    occupied.s.occupied = False
    assert occupied.step(15) == [], "high re-engaged without cycling after an offset conflict"

    dropped = active_replay(source)
    dropped.s.rc_ok = False
    assert dropped.step() == [(0, 0, 0, 0)], "RC loss did not clear the current offset"
    dropped.s.rc_ok = True
    assert dropped.step(60) == [], "RC recovery at high re-engaged unexpectedly"

    invalid = active_replay(source)
    invalid.s.roll = float("nan")
    invalid_roll = invalid.step(10)
    assert invalid_roll == [(0, 0, 0, 0)], "NaN roll did not release exactly once"

    passive = Replay(source)
    assert passive.step(300, sw=0) == [] and passive.step(sw=0, interval_ms=1) == []
    passive_high = passive.step(75)
    assert passive_high == [], "a faulty last low frame permitted a high-switch restart"
    assert peak(passive.step(300, sw=0)) == 0 and peak(passive.step(15)) > 0

    invalid_rpm = Replay(source)
    invalid_rpm.s.head = None
    assert invalid_rpm.step(300, sw=0) == []
    invalid_rpm.s.head = 1500
    assert invalid_rpm.step(300) == [], "an RPM-invalid low frame enabled a high switch"
    print(json.dumps({
        "qualified_low_no_writes": True,
        "high_uses_low_warmup": True,
        "middle_releases_once": True,
        "offset_conflict_requires_switch_cycle": True,
        "rc_loss_releases_and_high_not_rearmed": True,
        "invalid_rpm_low_did_not_rearm": True,
        "positive_output_with_invalid_roll_mps": peak(invalid_roll),
        "positive_output_after_fault_in_last_low_without_new_cycle_mps": peak(passive_high),
        "passive_fault_messages": list(passive.s.msgs.values()),
    }, indent=2))


if __name__ == "__main__":
    main()
