#!/usr/bin/env python3
"""Regression test for the control firmware, run on the PC.

sim/control_sim.c builds the real control sources (control interrupt, state
machine, FOC, encoder math, calibration, CAN protocol) against fake
peripherals and a simple motor model, runs a fixed list of scenarios and
prints what the firmware computed.  This script compares that output with
sim/control_reference.txt, bit for bit, and then checks a few results
against independent float64 math so the reference itself is known to be
sensible.

The reference was recorded from the firmware before the hardware/control
split.  A change that is meant to leave behaviour alone must reproduce it
exactly.  A change that is meant to alter behaviour will fail here: look at
the differences, and if they are the intended ones, re-record with

    python3 tools/test_control.py --record

and commit the new reference with the change.

What this does NOT cover: the ST HAL and register-level setup (clocks, ADC
triggering, PWM timer, flash, DRV8323), and timing.  Those need the bench.

Run:  make test      (or: make sim && python3 tools/test_control.py)
"""
import math
import os
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "build", "sim", "control_sim")
REFERENCE = os.path.join(HERE, "..", "sim", "control_reference.txt")

DTC_MIN, DTC_MAX = 0.0, 0.94        # boards/f446_3phase/board.h


def f32(word):
    return struct.unpack("<f", struct.pack("<I", int(word, 16)))[0]


def readable(line):
    """A record with its float32 words decoded, for the mismatch report."""
    out = []
    for tok in line.split():
        if len(tok) == 8 and all(c in "0123456789abcdef" for c in tok):
            out.append("%.6g" % f32(tok))
        else:
            out.append(tok)
    return " ".join(out)


def compare(lines, ref):
    bad = [i for i in range(min(len(lines), len(ref))) if lines[i] != ref[i]]
    if not bad and len(lines) == len(ref):
        return True
    scenario = ""
    shown = 0
    for i in range(min(len(lines), len(ref))):
        if ref[i].startswith("#"):
            scenario = ref[i]
        if lines[i] != ref[i] and shown < 8:
            print("  line %d, in %s" % (i + 1, scenario))
            print("    expected: " + readable(ref[i]))
            print("    got:      " + readable(lines[i]))
            shown += 1
    if len(lines) != len(ref):
        print("  %d records, expected %d" % (len(lines), len(ref)))
    print("  %d of %d records differ.  The last field of a state record is a running hash of every"
          % (len(bad), len(ref)))
    print("  control cycle so far, so the first differing record is where behaviour first changed.")
    return False


def records(lines, tag):
    return [l.split()[1:] for l in lines if l.split()[0] == tag]


def check(ok, what):
    if not ok:
        print("  FAILED: " + what)
    return ok


def sanity(lines):
    """Checks that do not depend on the reference."""
    ok = True

    # sine table: within 3e-5 of the real thing (1e-4 at thousands of radians, where the
    # float32 range reduction starts to show)
    worst = 0.0
    for r in records(lines, "sincos"):
        th, s, c = f32(r[0]), f32(r[1]), f32(r[2])
        err = max(abs(s - math.sin(th)), abs(c - math.cos(th)))
        worst = max(worst, err if abs(th) <= 100.0 else err * 0.3)
    ok &= check(worst < 3e-5, "sincos_lut error %.2e" % worst)

    # inverse dq0 then dq0 gives back d and q; phase values match the textbook transform
    worst = 0.0
    for r in records(lines, "park"):
        th, d, q, a, b, c, d2, q2 = [f32(x) for x in r]
        a_ref = d * math.cos(th) - q * math.sin(th)
        b_ref = d * math.cos(th - 2 * math.pi / 3) - q * math.sin(th - 2 * math.pi / 3)
        worst = max(worst, abs(d2 - d), abs(q2 - q), abs(a - a_ref), abs(b - b_ref), abs(a + b + c))
    ok &= check(worst < 5e-3, "dq0/abc error %.2e" % worst)

    # SVM: duties stay in range, and keep the line-to-line voltages while not saturated
    worst = 0.0
    for r in records(lines, "svm"):
        v_max, u, v, w, du, dv, dw = [f32(x) for x in r]
        ok &= check(all(DTC_MIN <= x <= DTC_MAX for x in (du, dv, dw)), "svm duty out of range")
        if v_max <= 0.0:
            ok &= check(du == dv == dw, "svm drives with no bus voltage")
        elif all(DTC_MIN < x < DTC_MAX for x in (du, dv, dw)):
            worst = max(worst, abs((du - dv) - (u - v) * 0.5 / v_max), abs((dv - dw) - (v - w) * 0.5 / v_max))
    ok &= check(worst < 1e-5, "svm line-to-line error %.2e" % worst)

    # vector limit
    for r in records(lines, "limit"):
        x0, y0, lim, x, y = [f32(v) for v in r[:5]]
        ok &= check(math.hypot(x, y) <= lim * (1 + 1e-5) + 1e-6, "limit_norm over the limit")

    # packed-integer round trip is within one step
    for r in records(lines, "pack"):
        bits = int(r[0])
        x, lo, hi, back = [f32(v) for v in r[2:]]
        ok &= check(abs(back - x) <= (hi - lo) / ((1 << bits) - 1) * 1.01, "float_to_uint round trip")

    # calibration: 7 pole pairs both times, phase order follows the encoder direction
    cal = records(lines, "cal")
    ok &= check([c[0] for c in cal] == ["0", "1", "0"] and all(c[1] == "7" for c in cal),
                "calibration result (phase order, pole pairs)")
    # as the firmware stands, the linearization table does not reduce the angle error in this
    # model (see the note in the pull request that added this test), so only bound it
    err = [f32(x) for x in records(lines, "elec_angle_error")[0]]
    ok &= check(err[0] < 0.15, "electrical angle error %.3f rad after calibration" % err[0])

    # position hold settles on the target, either encoder direction
    for r in records(lines, "pos_error"):
        ok &= check(abs(f32(r[0])) < 0.01, "position hold error %.4f rad" % f32(r[0]))

    # field weakening raises the top speed
    fw = {r[0]: abs(f32(r[1])) for r in records(lines, "fw_speed")}
    ok &= check(fw["1"] > fw["0"] * 1.03, "field weakening did not raise the speed (%.0f vs %.0f rad/s)" % (fw["1"], fw["0"]))

    # command timeout zeroes the commands
    for r in records(lines, "after_timeout"):
        ok &= check(all(f32(x) == 0.0 for x in r[:5]), "commands not zeroed by the CAN timeout")

    # malformed frames change nothing
    cmds = {}
    prev = None
    for l in lines:
        t = l.split()
        if t[0] in ("pv_nan", "pv_short", "tff_nan", "tff_long", "gains_nan", "unknown_op", "other_node"):
            ok &= check(t[1:6] == prev, "%s frame changed the commands" % t[0])
        if len(t) == 7 and t[0] in ("pv", "pv_clamp", "pv_nan", "pv_inf", "gains", "gains_clamp", "gains_nan", "tff",
                                    "tff_clamp", "tff_nan", "pv_short", "tff_long", "unknown_op", "other_node"):
            prev = t[1:6]
            cmds[t[0]] = [f32(x) for x in t[1:6]]
    ok &= check(cmds["pv_clamp"][:2] == [12.5, -65.0], "SET_PV not clamped")
    ok &= check(cmds["gains_clamp"][2:4] == [500.0, 0.0], "SET_GAINS not clamped")
    ok &= check(not any(math.isnan(x) for c in cmds.values() for x in c), "NaN reached the commands")

    # faults: overvoltage, then overcurrent, then both
    ok &= check([r[0] for r in records(lines, "fault_capture")] == ["1", "2", "3"], "fault bits")
    ok &= check([r[0] for r in records(lines, "boot_pending")] == ["0", "1"], "bootloader entry outside the menu")
    ok &= check(not any(l.startswith("ERROR_HANDLER") for l in lines), "Error_Handler was called")
    return ok


def main():
    out = subprocess.run([SIM], stdout=subprocess.PIPE, check=True).stdout.decode()
    lines = out.splitlines()

    if "--record" in sys.argv:
        with open(REFERENCE, "w", newline="\n") as f:
            f.write(out)
        print("recorded %d records to %s" % (len(lines), os.path.relpath(REFERENCE)))
        return 0

    with open(REFERENCE) as f:
        ref = f.read().splitlines()

    print("control firmware vs reference (%d records, %s control cycles)" % (len(ref), ref[-1].split()[1]))
    same = compare(lines, ref)
    print("  matches the reference" if same else "  DOES NOT MATCH the reference")
    sane = sanity(lines)
    if sane:
        print("  independent checks passed")
    return 0 if (same and sane) else 1


if __name__ == "__main__":
    sys.exit(main())
