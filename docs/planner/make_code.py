"""Turns a finished plan into the robot's route table: python3 docs/planner/make_code.py 183 (reads skills183.plan, writes include/skills183.hpp)
or: make_code.py 183 other.plan other.hpp"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); T = 23.8
RUN = sys.argv[1]
PLAN = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, f"skills{RUN}.plan"); OUT = sys.argv[3] if len(sys.argv) > 3 else os.path.join(HERE, "..", "..", "include", f"skills{RUN}.hpp")
GRIP = {"188": 55, "183": 42}[RUN] # how fast it takes curves (in/s^2 sideways): the 183 is the safe one
NAME = {"G2": "Goal 2", "G3": "Goal 3", "TALL": "the tall goal", "LS": "the left short goal", "BR": "the bottom-right short goal"}
GOAL = {"G2": (0, -2*T, -T, 11.35), "G3": (1, -T, -2*T, 11.35), "TALL": (2, 0, 0, 12.35), "LS": (3, -2*T, T, 11.35), "BR": (4, T, -2*T, 11.35)}
STACK = {"A": (-69.5, 24), "C": (-69.5, -24), "FS": (-T, -T), "CS": (-2*T, -2*T), "B": (-24, -69.5), "D": (24, -69.5), "R2": (69.5, 24), "FS2": (T, T),
         "CS2": (2*T, 2*T), "T2": (24, 69.5), "T": (-24, 69.5), "X0": (69.5, -24)}
PIN = {k + s: (x + a, y + b) for k, x, y in (("KB", T, -T), ("KL", -T, T)) for s, a, b in (("W", -5, 0), ("E", 5, 0), ("S", 0, -5), ("N", 0, 5))} # cluster pins
lines = open(PLAN).read().splitlines()[1:]
# curves changed by smooth.cpp, if it ran
LEGS = PLAN.replace(".plan", ".legs"); legs = {}; POSE = {}
if os.path.exists(LEGS):
    for a in open(LEGS): a = a.split(); legs[int(a[0])] = (float(a[1]), float(a[2]), int(a[3]), float(a[4]), float(a[5]), float(a[6])); POSE[int(a[0])] = tuple(map(float, a[7:11]))
rows, i, t, leg, h, load, on = [], 0, 0.0, None, 0.0, 0, {}
w = lambda a: (a + 180) % 360 - 180
while i < len(lines):
    q = lines[i].split()
    if q[0] == "M":
        t += float(q[2]); e, bend, spin, to, k1, k2 = float(q[4]), float(q[5]), int(q[6]), float(q[7]), float(q[8]), float(q[9])
        leg = (round(e, 2) if e > .2 else 0, round(w(h + bend), 1) if e > .2 else 0, spin, round(w(to), 1) if spin else 0, round(k1, 3), round(k2, 3)); i += 1 + int(q[1]); continue
    ty, who, mode, x, y, h = q[1], q[2], int(q[3]), float(q[4]), float(q[5]), float(q[6]); t += float(q[7]) + float(q[8]); goal, tx, ty_, reach, note = -1, 0, 0, 0, ""
    if ty in "ST": act, note = "H", "left toggle (start)" if ty == "S" else "bottom toggle"
    elif ty == "G": act = "S"; goal, tx, ty_, reach = GOAL[who]; on[who] = on.get(who, 0) + 1; note = f"{who} piece {on[who]}"
    elif ty == "L": act = "L"; load += 1; note = f"load {load}: {'BARE PIN' if who == 'bare' else 'stack'}"
    elif who in PIN: act = "C"; tx, ty_ = PIN[who]; reach = -9.45; note = f"cluster pin {who}"
    else: act = "I" if mode else ("W" if max(map(abs, STACK[who])) > 60 else "G"); tx, ty_ = STACK[who]; reach = -9.45 if mode else 11.35; note = f"stack {who}"
    if len(rows) in POSE: x, y, h, t = POSE[len(rows)]
    l = legs.get(len(rows)) or leg or (0, 0, 0, 0, .3, .3)
    rows.append(f"\t{{'{act}', {x:.2f}f, {y:.2f}f, {w(h):.2f}f, {goal}, {tx:.1f}f, {ty_:.1f}f, {reach:.2f}f, {t:.2f}f, {{{l[0]:.2f}f, {l[1]:.1f}f, {'true' if l[2] else 'false'}, {l[3]:.1f}f, {l[4]:.3f}f, {l[5]:.3f}f}}}}, // {note}"); i += 1
counts = ", ".join(f"{n} on {NAME[g]}" for g, n in on.items())
out = f'''#pragma once

#include "plan_step.hpp"

// The {RUN} skills route. MADE BY docs/planner/make_code.py from docs/planner/skills{RUN}.plan: change the plan, not this file.
// {counts}, park. Red side.

inline constexpr float SKILLS_{RUN}_GRIP = {GRIP}; // in/s^2 sideways: how fast it takes curves
inline constexpr PlanStep SKILLS_{RUN}[] = {{
''' + "\n".join(rows) + f"\n}};\ninline constexpr int SKILLS_{RUN}_COUNT = sizeof(SKILLS_{RUN}) / sizeof(PlanStep);\n"
open(OUT, "w").write(out); print(len(rows), "steps,", round(t, 2), "s")
