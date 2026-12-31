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
            k = (DTC_MAX - DTC_MIN) / (math.sqrt(3.0) * v_max)      # = 1 / v_bus: duty difference x bus voltage = line-to-line volts
            worst = max(worst, abs((du - dv) - (u - v) * k), abs((dv - dw) - (v - w) * k))
    ok &= check(worst < 1e-5, "svm line-to-line error %.2e" % worst)

    # the voltage the firmware says it applies is the voltage the motor model needs
    # (0.10 ohm, 60 uH, 0.004 Wb, 7 pole pairs), at speed in the velocity scenario
    worst, n = 0.0, 0
    for r in records(lines, "vel"):
        th, w, i_d, i_q = [f32(x) for x in r[4:8]]
        v_d, v_q = f32(r[15]), f32(r[16])
        w_e = 7.0 * w
        need = math.hypot(0.10 * i_d - w_e * 60e-6 * i_q, 0.10 * i_q + w_e * (0.004 + 60e-6 * i_d))
        if need > 0.8:
            worst = max(worst, abs(math.hypot(v_d, v_q) / need - 1.0))
            n += 1
    ok &= check(n >= 10 and worst < 0.06, "commanded voltage vs the motor's (%d records): worst %.1f %% apart" % (n, 100.0 * worst))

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
    # the linearization table removes most of the encoder's error: the electrical angle error
    # after calibration against the same motor with the table left out
    err = [f32(x) for x in records(lines, "elec_angle_error")[0]]
    ok &= check(err[0] < 0.02 and err[0] < 0.2 * err[1],
                "electrical angle error %.4f rad with the linearization table, %.4f rad without" % (err[0], err[1]))

    # position hold settles on the target, either encoder direction
    for r in records(lines, "pos_error"):
        ok &= check(abs(f32(r[0])) < 0.01, "position hold error %.4f rad" % f32(r[0]))

    # field weakening raises the top speed
    fw = {r[0]: abs(f32(r[1])) for r in records(lines, "fw_speed")}
    ok &= check(fw["1"] > fw["0"] * 1.02, "field weakening did not raise the speed (%.0f vs %.0f rad/s)" % (fw["1"], fw["0"]))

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

    # faults: overvoltage, then overcurrent, then both, then a hardware trip (with its code)
    ok &= check([r[0] for r in records(lines, "fault_capture")] == ["1", "2", "3", "4"], "fault bits")
    ok &= check(records(lines, "fault_capture")[3][1] == "9", "hardware trip code not captured")
    ok &= check(all(r[1] == "0" and r[3] == "0" for r in records(lines, "hw_idle")), "hardware trip latched with the gate drive off")
    ok &= check(all(r[3] == "4" for r in records(lines, "hw")) and records(lines, "hw_cleared")[0][3] == "0",
                "hardware trip did not latch as a fault while driving, or did not clear")
    ok &= check([r[0] for r in records(lines, "boot_pending")] == ["0", "1"], "bootloader entry outside the menu")

    # gains from the motor's resistance and inductance: the sim's motor is
    # 0.10 ohm, 60 uH, and I_BW is 1000 Hz
    i = lines.index("# current loop gains from the motor's resistance and inductance in the config")
    boots = [l.split() for l in lines[i:] if l.startswith("boot ")][:3]
    k = [f32(b[7]) for b in boots]
    ki = [f32(b[8]) for b in boots]
    ok &= check(abs(k[1] - 2*math.pi*1000.0*60e-6) < 1e-6 and abs(ki[1] - 0.10/60e-6*25e-6) < 1e-7,
                "gains from R and L: k %.5f V/A, ki %.5f per cycle" % (k[1], ki[1]))
    ok &= check(abs(k[0] - 0.12) < 1e-6 and abs(ki[0] - 0.045) < 1e-7 and k[2] == k[0] and ki[2] == ki[0],
                "default gains when R or L is not set")
    ok &= check(not any(l.startswith("ERROR_HANDLER") for l in lines), "Error_Handler was called")
    return ok


# Loop-rate check.  `control_sim rate` runs one scenario written in
# milliseconds and prints plain numbers; the Makefile also builds the program
# with the loop period set to 50 and 100 us.  What the firmware does in time
# must not depend on its loop rate: each result has to agree with the 40 kHz
# one within (absolute, relative) tolerance.  The tolerances are a few times
# the differences seen when this was written, which come from the coarser
# sampling itself (a 10 kHz loop cannot time anything to better than 100 us).
RATE_TOLERANCE = {
    "cal_seconds": (0.0, 0.0), "cal_ppairs": (0.0, 0.0), "cal_phase_order": (0.0, 0.0),
    "cal_e_zero": (16, 0.0),                # encoder counts of 65536
    "pos_error_20ms": (0.01, 0.0), "pos_error_50ms": (0.003, 0.0), "pos_error_100ms": (0.002, 0.0),
    "pos_error_250ms": (0.002, 0.0), "pos_error_1000ms": (0.002, 0.0),      # rad
    "vel_100ms": (0.0, 0.02), "vel_1000ms": (0.0, 0.02), "vel_estimate": (0.0, 0.02),
    "vel_i_q": (0.0, 0.15),                 # one filtered sample of a noisy current
    "tff_i_q": (0.0, 0.05), "tff_vel": (0.0, 0.02),
    "timeout_ms": (0.5, 0.0), "vbus_filter_us": (110.0, 0.0),
}


def rate_results(suffix):
    out = subprocess.run([SIM + suffix, "rate"], stdout=subprocess.PIPE, check=True).stdout.decode()
    return {l.split()[1]: float(l.split()[2]) for l in out.splitlines() if l.startswith("rate ")}


def rate_check():
    base = rate_results("")
    ok = check(abs(base["loop_hz"] - 40000.0) < 1.0 and set(RATE_TOLERANCE) == set(base) - {"loop_hz"},
               "loop-rate scenario reports the results the check expects")
    ok &= check(abs(base["timeout_ms"] - 25.0) < 0.1 and abs(base["vel_1000ms"] - 36.3) < 1.0,
                "loop-rate scenario at 40 kHz: timeout %.2f ms, speed %.1f rad/s" % (base["timeout_ms"], base["vel_1000ms"]))
    for suffix, hz in (("_20k", 20000.0), ("_10k", 10000.0)):
        r = rate_results(suffix)
        ok &= check(abs(r["loop_hz"] - hz) < 1.0, "%s build runs at %.0f Hz" % (suffix, hz))
        for name, (tol_abs, tol_rel) in RATE_TOLERANCE.items():
            limit = tol_abs + tol_rel*abs(base[name])
            ok &= check(abs(r[name] - base[name]) <= limit,
                        "%s at %.0f kHz: %.6g vs %.6g at 40 kHz (allowed %.3g)" % (name, hz/1000.0, r[name], base[name], limit))
    return ok


# d/q table checks, on the build with the simulation motor's table compiled in
# (sim/tables/dq_psi_sim.h).  The motor model, as in sim/control_sim.c:
M_PP, M_R, M_L, M_FLUX, M_B = 7.0, 0.10, 60e-6, 0.004, 1e-3
TABLE_I_MAX = 40.0
TABLE_V_MARGIN = 0.95           # DQ_TABLE_V_MARGIN: the table plans to use this much of the modulator's limit
V_LIMIT = (DTC_MAX - DTC_MIN)/math.sqrt(3.0)    # the modulator's limit: phase amplitude per volt of bus
CHECK_FILE = os.path.join(HERE, "..", "sim", "tables", "dq_psi_sim_check.txt")


def motor_voltage(i_d, i_q, w):
    """Steady-state phase voltage amplitude of the motor model."""
    w_e = M_PP*w
    return math.hypot(M_R*i_d - w_e*M_L*i_q, M_R*i_q + w_e*(M_FLUX + M_L*i_d))


def least_current(torque, w, v_lim):
    """(i_d, i_q) of least magnitude making `torque` within the voltage
    limit, or None: brute force over i_d, independent of the table."""
    i_q = torque/(1.5*M_PP*M_FLUX)
    for k in range(0, 40001):
        i_d = -k*0.001
        if math.hypot(i_d, i_q) > TABLE_I_MAX:
            return None
        if motor_voltage(i_d, i_q, w) <= v_lim:
            return i_d, i_q
    return None


def most_torque(w, v_lim, sign):
    """The largest torque of that sign within the current and voltage limits."""
    best = 0.0
    for k in range(0, 4001):
        i_d = -k*0.01
        lo, hi = 0.0, math.sqrt(max(TABLE_I_MAX**2 - i_d**2, 0.0))
        if motor_voltage(i_d, 0.0, w) > v_lim and motor_voltage(i_d, sign*hi, w) > v_lim:
            continue
        if motor_voltage(i_d, sign*hi, w) > v_lim:
            for _ in range(40):             # voltage rises with |i_q| from the feasible end
                mid = 0.5*(lo + hi)
                if motor_voltage(i_d, sign*mid, w) <= v_lim:
                    lo = mid
                else:
                    hi = mid
            hi = lo
        best = max(best, 1.5*M_PP*M_FLUX*hi)
    return sign*best


def table_check():
    sim = SIM + "_table"
    # 1. the table build with the table switched off is the default build
    out = subprocess.run([sim], stdout=subprocess.PIPE, check=True).stdout.decode().splitlines()
    base = subprocess.run([SIM], stdout=subprocess.PIPE, check=True).stdout.decode().splitlines()
    keep = lambda lines: [l for l in lines if not l.startswith("console ")]     # the setup screen has one more line
    ok = check(keep(out) == keep(base), "a build with a d/q table, table switched off, behaves as a build without one")

    # 2. the C lookup the firmware uses against the generator's own float64 lookup
    with open(CHECK_FILE) as f:
        rows = [[float(x) for x in l.split()] for l in f if not l.startswith("#")]
    feed = "".join("%.9g %.9g %.9g %.9g\n" % tuple(r[:4]) for r in rows)
    got = subprocess.run([sim, "lookup"], input=feed.encode(), stdout=subprocess.PIPE, check=True).stdout.decode().splitlines()
    worst = 0.0
    for r, g in zip(rows, got):
        i_d, i_q, torque, env = (float(x) for x in g.split())
        pct, t_hi, t_lo = r[2], r[6], r[7]
        want_env = t_lo if pct < 0 else t_hi
        worst = max(worst, abs(i_d - r[4]), abs(i_q - r[5]), 40.0*abs(env - want_env), 40.0*abs(torque - abs(pct)*want_env))
    ok &= check(len(got) == len(rows) and worst < 0.02,
                "C lookup vs the generator's lookup over %d points: worst difference %.4f A (torque scaled to amps)" % (len(rows), worst))

    # 3. the firmware driving the motor model through the table
    out = subprocess.run([sim, "table"], stdout=subprocess.PIPE, check=True).stdout.decode().splitlines()
    status = [l.split() for l in out if l.startswith("table_status")][0]
    ok &= check(status[1:4] == ["1", "1", "2"], "table present and in use")
    kt = 1.5*M_PP*M_FLUX
    n = 0
    for l in out:
        t = l.split()
        if t[0] != "table" or t[1] == "stop":
            continue
        n += 1
        tag, throttle = t[1], int(t[2])
        w, v_bus, cmd, i_d, i_q, v_d, v_q, t_cmd, t_avail, fw_d, fw_q = (float(x) for x in t[3:14])
        where = "%s %g at %g rad/s, %g V" % ("throttle" if throttle else "torque", cmd, w, v_bus)
        v_lim = TABLE_V_MARGIN*V_LIMIT*v_bus
        speed, mirror = abs(w), (-1.0 if w < 0 else 1.0)
        ok &= check(t[14] == "0", where + ": no fault")
        if tag == "soft_ov":
            ok &= check(abs(t_cmd) < 1e-5 and abs(i_q) < 0.3 and i_d < -5.0, where + ": above V_BUS_MAX no torque, field weakening kept")
            continue
        # what the firmware says it is doing
        if throttle:
            ok &= check(abs(t_cmd - cmd*abs(t_avail)) < 0.005, where + ": torque command is the throttle times the available torque")
        else:
            ok &= check(abs(t_cmd - max(min(cmd, abs(t_avail)), -abs(t_avail))) < 0.005, where + ": torque command is the demand, limited to what is available")
        # what the motor actually did
        ok &= check(abs(kt*i_q - t_cmd) < 0.01 + 0.01*abs(t_cmd), where + ": motor torque %.4f vs commanded %.4f" % (kt*i_q, t_cmd))
        ok &= check(math.hypot(i_d, i_q) < 1.01*TABLE_I_MAX, where + ": current within the limit")
        if t_avail != 0.0:
            ok &= check(math.hypot(v_d, v_q) < 1.01*v_lim, where + ": voltage %.2f within %.2f" % (math.hypot(v_d, v_q), v_lim))
        else:
            # past the top speed on this side nothing fits: the table holds its
            # least-flux, zero-torque point, and the modulator's own limit holds
            ok &= check(math.hypot(v_d, v_q) < 1.01*V_LIMIT*v_bus and abs(kt*i_q) < 0.02, where + ": held at no torque past the top speed")
        # against the limits and the least-current point worked out from the motor model alone
        side = mirror*cmd if cmd != 0 else 1.0          # a zero command reports the motoring side
        best = most_torque(speed, v_lim, 1.0 if side > 0 else -1.0)
        # 0.02 N-m is 1.2 % of peak torque: near the top speed the envelope is steep in the
        # flux limit and the table's linear interpolation between rows shows
        ok &= check(abs(abs(t_avail) - abs(best)) < 0.02 + 0.02*abs(best),
                    where + ": available torque %.4f vs %.4f from the motor model" % (abs(t_avail), abs(best)))
        ref = least_current(mirror*t_cmd, speed, v_lim)
        if ref is not None:
            ok &= check(abs(i_d - ref[0]) < 0.6 and abs(mirror*i_q - ref[1]) < 0.4,
                        where + ": currents (%.2f, %.2f) vs least-current (%.2f, %.2f)" % (i_d, mirror*i_q, ref[0], ref[1]))
    ok &= check(n == 54, "all table points ran (%d)" % n)
    pos = [l.split() for l in out if l.startswith("table_position")][0]
    ok &= check(abs(float(pos[1])) < 0.002 and pos[2] == "0", "position hold through the table: error %.5f rad" % float(pos[1]))
    run = [l.split() for l in out if l.startswith("table_runup")][0]
    w, i_d, i_q, t_avail = (float(x) for x in run[1:5])
    v_lim = TABLE_V_MARGIN*V_LIMIT*24.0
    ok &= check(run[5] == "0" and w > 500.0 and i_d < -20.0 and abs(kt*i_q - M_B*w) < 0.02
                and abs(M_B*w - abs(most_torque(w, v_lim, 1.0))) < 0.03,
                "free run at full throttle settles in field weakening where the available torque meets the drag: %.0f rad/s" % w)
    return ok


# --------------------------------------------------------------------------
# Encoder age check.  The `_age` build reads an encoder whose angle is 20 us
# old at the current sample (a slow link read ahead of time), with the
# firmware's ENC_AGE set to match.  The electrical angle must then stay on
# the motor's at speed: within 0.003 rad, and within a tenth of the lag there
# would be with no correction.
def age_check():
    out = subprocess.run([SIM + "_age", "age"], stdout=subprocess.PIPE, check=True).stdout.decode()
    rows = [[float(x) for x in l.split()[1:]] for l in out.splitlines() if l.startswith("age ") and not l.startswith("age seconds")]
    ok = check(len(rows) == 4, "encoder age scenario reports four speeds")
    for w, err, lag in rows:
        ok &= check(abs(lag) > 0.02 and abs(err) < 0.003 and abs(err) < 0.1*abs(lag),
                    "encoder age at %.0f rad/s: angle error %.4f rad (%.4f rad without the correction)" % (w, err, lag))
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
    rate = rate_check()
    if rate:
        print("  loop-rate check passed (20 and 10 kHz agree with 40 kHz)")
    age = age_check()
    if age:
        print("  encoder age check passed (20 us old reading at 10 kHz)")
    table = table_check()
    if table:
        print("  d/q table checks passed")
    return 0 if (same and sane and rate and age and table) else 1


if __name__ == "__main__":
    sys.exit(main())
