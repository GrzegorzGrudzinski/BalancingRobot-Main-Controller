"""
replay_log.py - a robot log through the firmware core on the PC (step 16.8).

Every telemetry row becomes a CoreApiInput (raw IMU, ESP frame, link), robotCoreStep() runs on it and its
out_l and robot_state are compared with the logged ones. Same firmware -> same outputs to float precision.
That is the regression test of every refactoring step: before and after, the same log must give the same.

Logs from telemetry v4 and v5 (before 16.8) have no button bit, so the start cannot be replayed: the core runs in STANDBY
on the rows before BALANCING (filters warm, as on the robot) and enters BALANCING where the log does
(core_replay_enter_balancing). Logs with PC commands (pc_step.py) differ after the first command: the commands
are not in the telemetry (only in *.events.csv).
imu_ok is taken from the imu_error_count increments.

  make -C sil lib && python3 sil/replay_log.py LOG.csv [--tol 1e-4]
"""
import argparse
import math
import os
import sys

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robot_core as rc  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("log")
ap.add_argument("--tol", type=float, default=1e-4, help="[A] max |out_l difference| counted as equal")
ap.add_argument("--plot", action="store_true")
a = ap.parse_args()

df = pd.read_csv(a.log, skipinitialspace=True)
imu_err = np.diff(df.imu_error_count.values, prepend=df.imu_error_count.values[0]) > 0
has_flags = "flags" in df.columns


def row_input(i):
    r = df.iloc[i]
    d = {"pitch": r.pitch, "ax": r.acc_x, "ay": r.acc_y, "az": r.acc_z, "gx": r.gyro_x, "gy": r.gyro_y, "gz": r.gyro_z,
         "imu_ok": int((int(r.flags) >> 1) & 1) if has_flags else int(not imu_err[i]),
         "fb_status": int(r.motor_status), "fb_error": int(r.motor_error),
         "fb_rx_seq": int(r.ack_seq), "fb_tx_seq": int(r.esp_tx_seq),
         "left_pos": r.left_wheel_pos, "right_pos": r.right_wheel_pos,
         "left_vel": r.mot1_vel, "right_vel": r.mot2_vel, "left_A": r.mot1_A, "right_A": r.mot2_A,
         "fb_age_us": int(r.fb_age_us), "rtt_us": int(r.rtt_us), "cmd_seq": int(r.cmd_seq),
         "button": int(r.flags) & 1 if has_flags else 0, "time_ms": int(r.timestamp_ms)}
    return d


state = df.robot_state.values
start = 0 if has_flags else int(np.argmax(state == 3))
if not has_flags and state[start] != 3:
    sys.exit("no BALANCING in the log")
core = rc.RobotCore()

if not has_flags:
    # rows before BALANCING: whole core steps in STANDBY (no button) -> the pitch filter and the 14.5b
    # pitch-rate low-pass run as on the robot, the state machine waits; then enter BALANCING where the log does
    for i in range(start):
        core.step(dict(row_input(i), button=0))
    core.replay_enter_balancing()

out_l, st, pitch = [], [], []
for i in range(start, len(df)):
    o = core.step(row_input(i))
    out_l.append(o["out_l"])
    st.append(o["state"])
    pitch.append(o["pitch"])
out_l, st, pitch = np.array(out_l), np.array(st), np.array(pitch)
ref, ref_st = df.out_l.values[start:], state[start:]
d = out_l - ref
seq_gaps = int(np.sum(np.diff(df.sequence.values[start:]) != 1))
t = (df.timestamp_ms.values[start:] - df.timestamp_ms.values[start]) / 1000.0
print(f"{os.path.basename(a.log)}: replay from row {start} ({'start of the log' if has_flags else 'first BALANCING'}), "
      f"{len(d)} cycles, lost frames in the log: {seq_gaps}")
print(f"out_l: max |d| {np.max(np.abs(d)):.2e} A, RMS {math.sqrt(np.mean(d ** 2)):.2e} A, "
      f"cycles with |d| > {a.tol:g} A: {int(np.sum(np.abs(d) > a.tol))}")
bal = (ref_st == 3) & (st == 3)
dp = pitch - df.pitch.values[start:]
print(f"in BALANCING (both): pitch max |d| {np.max(np.abs(dp[bal])):.4f} deg, out_l max |d| {np.max(np.abs(d[bal])):.2e} A, "
      f"RMS {math.sqrt(np.mean(d[bal] ** 2)):.2e} A, cycles > {a.tol:g} A: {int(np.sum(np.abs(d[bal]) > a.tol))} of {int(bal.sum())}")
big = np.nonzero(bal & (np.abs(d) > a.tol))[0]
if len(big):
    runs = np.split(big, np.nonzero(np.diff(big) > 1)[0] + 1)
    print("  differences in BALANCING, as runs (start [s], cycles, max |d| [A]): " +
          ", ".join(f"({t[r[0]]:.3f}, {len(r)}, {np.max(np.abs(d[r])):.2e})" for r in runs[:8]))
diff_st = np.nonzero(st != ref_st)[0]
print("robot_state: " + ("same in every cycle" if len(diff_st) == 0 else
      f"differs in {len(diff_st)} cycles, first at {t[diff_st[0]]:.3f} s (replay {rc.STATES[st[diff_st[0]]]}, "
      f"log {rc.STATES[int(ref_st[diff_st[0]])]})"))
if a.plot:
    import matplotlib.pyplot as plt
    plt.plot(t, ref, label="log out_l"); plt.plot(t, out_l, "--", label="replay out_l")
    plt.plot(t, d * 100, label="difference x100"); plt.legend(); plt.xlabel("t [s]"); plt.show()
