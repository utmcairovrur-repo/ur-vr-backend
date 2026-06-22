#!/usr/bin/env python3
"""Visualize controller and robot TCP trajectories from debug log."""

import re
import sys
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
from matplotlib.gridspec import GridSpec

LOG_FILE = sys.argv[1] if len(sys.argv) > 1 else "debug_2026-06-10T16-07-27.log"

# ── parse ─────────────────────────────────────────────────────────────────────
RE_SAMPLE = re.compile(
    r"(\d{2}:\d{2}:\d{2}).*sample: pos=\[([^\]]+)\] quat=\[([^\]]+)\]"
)
RE_SERVO = re.compile(
    r"(\d{2}:\d{2}:\d{2}).*servo_tool: xyz=\[([^\]]+)\] rotvec=\[([^\]]+)\]"
)
RE_TARGET = re.compile(
    r"(\d{2}:\d{2}:\d{2}).*track #(\d+): .*target=\[([^\]]+)\]"
)

ctrl_t, ctrl_xyz = [], []
robot_t, robot_xyz = [], []
target_t, target_n, target_xyz = [], [], []

def parse_floats(s):
    return [float(v) for v in s.split(",")]

def ts_to_sec(ts):
    h, m, s = ts.split(":")
    return int(h) * 3600 + int(m) * 60 + float(s)

with open(LOG_FILE) as f:
    for line in f:
        m = RE_SAMPLE.search(line)
        if m:
            ctrl_t.append(ts_to_sec(m.group(1)))
            ctrl_xyz.append(parse_floats(m.group(2)))
            continue
        m = RE_SERVO.search(line)
        if m:
            robot_t.append(ts_to_sec(m.group(1)))
            robot_xyz.append(parse_floats(m.group(2)))
            continue
        m = RE_TARGET.search(line)
        if m:
            target_t.append(ts_to_sec(m.group(1)))
            target_n.append(int(m.group(2)))
            target_xyz.append(parse_floats(m.group(3))[:3])

ctrl_xyz = np.array(ctrl_xyz) if ctrl_xyz else np.empty((0, 3))
robot_xyz = np.array(robot_xyz) if robot_xyz else np.empty((0, 3))
target_xyz = np.array(target_xyz) if target_xyz else np.empty((0, 3))
ctrl_t = np.array(ctrl_t) - (ctrl_t[0] if ctrl_t else 0)
robot_t = np.array(robot_t) - (robot_t[0] if robot_t else 0)

print(f"Controller samples : {len(ctrl_xyz)}")
print(f"Robot servo_tool   : {len(robot_xyz)}")
print(f"Track targets      : {len(target_xyz)}")

# ── figure ────────────────────────────────────────────────────────────────────
fig = plt.figure(figsize=(18, 10))
fig.suptitle("VR Controller vs Robot TCP — Trajectory Visualization", fontsize=14, fontweight="bold")
gs = GridSpec(3, 3, figure=fig, hspace=0.45, wspace=0.35)

# --- 3D trajectory ---
ax3d = fig.add_subplot(gs[:, 0], projection="3d")
if len(ctrl_xyz):
    ax3d.plot(ctrl_xyz[:, 0], ctrl_xyz[:, 1], ctrl_xyz[:, 2],
              color="royalblue", lw=0.8, alpha=0.7, label="Controller")
    ax3d.scatter(*ctrl_xyz[0], color="blue", s=40, zorder=5, label="Ctrl start")
    ax3d.scatter(*ctrl_xyz[-1], color="navy", s=40, marker="x", zorder=5, label="Ctrl end")
if len(robot_xyz):
    ax3d.plot(robot_xyz[:, 0], robot_xyz[:, 1], robot_xyz[:, 2],
              color="tomato", lw=0.8, alpha=0.7, label="Robot TCP")
    ax3d.scatter(*robot_xyz[0], color="red", s=40, zorder=5, label="Robot start")
    ax3d.scatter(*robot_xyz[-1], color="darkred", s=40, marker="x", zorder=5, label="Robot end")
ax3d.set_xlabel("X (m)"); ax3d.set_ylabel("Y (m)"); ax3d.set_zlabel("Z (m)")
ax3d.set_title("3D Trajectory")
ax3d.legend(fontsize=7, loc="upper left")

# --- XY top-down ---
ax_xy = fig.add_subplot(gs[0, 1])
if len(ctrl_xyz):
    ax_xy.plot(ctrl_xyz[:, 0], ctrl_xyz[:, 1], color="royalblue", lw=0.8, alpha=0.7, label="Controller")
if len(robot_xyz):
    ax_xy.plot(robot_xyz[:, 0], robot_xyz[:, 1], color="tomato", lw=0.8, alpha=0.7, label="Robot TCP")
ax_xy.set_xlabel("X (m)"); ax_xy.set_ylabel("Y (m)")
ax_xy.set_title("Top-Down (XY)"); ax_xy.legend(fontsize=7); ax_xy.grid(True, alpha=0.3)

# --- XZ side ---
ax_xz = fig.add_subplot(gs[1, 1])
if len(ctrl_xyz):
    ax_xz.plot(ctrl_xyz[:, 0], ctrl_xyz[:, 2], color="royalblue", lw=0.8, alpha=0.7, label="Controller")
if len(robot_xyz):
    ax_xz.plot(robot_xyz[:, 0], robot_xyz[:, 2], color="tomato", lw=0.8, alpha=0.7, label="Robot TCP")
ax_xz.set_xlabel("X (m)"); ax_xz.set_ylabel("Z (m)")
ax_xz.set_title("Side View (XZ)"); ax_xz.legend(fontsize=7); ax_xz.grid(True, alpha=0.3)

# --- YZ front ---
ax_yz = fig.add_subplot(gs[2, 1])
if len(ctrl_xyz):
    ax_yz.plot(ctrl_xyz[:, 1], ctrl_xyz[:, 2], color="royalblue", lw=0.8, alpha=0.7, label="Controller")
if len(robot_xyz):
    ax_yz.plot(robot_xyz[:, 1], robot_xyz[:, 2], color="tomato", lw=0.8, alpha=0.7, label="Robot TCP")
ax_yz.set_xlabel("Y (m)"); ax_yz.set_ylabel("Z (m)")
ax_yz.set_title("Front View (YZ)"); ax_yz.legend(fontsize=7); ax_yz.grid(True, alpha=0.3)

# --- time series X ---
ax_tx = fig.add_subplot(gs[0, 2])
if len(ctrl_xyz):
    ax_tx.plot(ctrl_t, ctrl_xyz[:, 0], color="royalblue", lw=0.8, alpha=0.8, label="Controller")
if len(robot_xyz):
    ax_tx.plot(robot_t, robot_xyz[:, 0], color="tomato", lw=0.8, alpha=0.8, label="Robot TCP")
ax_tx.set_ylabel("X (m)"); ax_tx.set_title("X vs Time")
ax_tx.legend(fontsize=7); ax_tx.grid(True, alpha=0.3)

# --- time series Y ---
ax_ty = fig.add_subplot(gs[1, 2])
if len(ctrl_xyz):
    ax_ty.plot(ctrl_t, ctrl_xyz[:, 1], color="royalblue", lw=0.8, alpha=0.8, label="Controller")
if len(robot_xyz):
    ax_ty.plot(robot_t, robot_xyz[:, 1], color="tomato", lw=0.8, alpha=0.8, label="Robot TCP")
ax_ty.set_ylabel("Y (m)"); ax_ty.set_title("Y vs Time")
ax_ty.legend(fontsize=7); ax_ty.grid(True, alpha=0.3)

# --- time series Z ---
ax_tz = fig.add_subplot(gs[2, 2])
if len(ctrl_xyz):
    ax_tz.plot(ctrl_t, ctrl_xyz[:, 2], color="royalblue", lw=0.8, alpha=0.8, label="Controller")
if len(robot_xyz):
    ax_tz.plot(robot_t, robot_xyz[:, 2], color="tomato", lw=0.8, alpha=0.8, label="Robot TCP")
ax_tz.set_xlabel("Time (s)"); ax_tz.set_ylabel("Z (m)"); ax_tz.set_title("Z vs Time")
ax_tz.legend(fontsize=7); ax_tz.grid(True, alpha=0.3)

plt.savefig("trajectory_viz.png", dpi=150, bbox_inches="tight")
print("Saved: trajectory_viz.png")
plt.show()
