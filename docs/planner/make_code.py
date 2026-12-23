"""Turns the finished plan into the robot's route table: python3 docs/planner/make_code.py (writes include/skills188.hpp)."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); T = 23.8
PLAN = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "skills188.plan"); OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "..", "..", "include", "skills188.hpp")
GOAL = {"G2": (0, -2*T, -T, 11.35), "G3": (1, -T, -2*T, 11.35), "TALL": (2, 0, 0, 12.35), "LS": (3, -2*T, T, 11.35), "BR": (4, T, -2*T, 11.35)}
STACK = {"A": (-69.5, 24), "C": (-69.5, -24), "FS": (-T, -T), "CS": (-2*T, -2*T), "B": (-24, -69.5), "D": (24, -69.5), "R2": (69.5, 24), "FS2": (T, T),
         "CS2": (2*T, 2*T), "T2": (24, 69.5), "T": (-24, 69.5), "X0": (69.5, -24)}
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
    else: act = "I" if mode else ("W" if max(map(abs, STACK[who])) > 60 else "G"); tx, ty_ = STACK[who]; reach = -9.45 if mode else 11.35; note = f"stack {who}"
    if len(rows) in POSE: x, y, h, t = POSE[len(rows)]
    l = legs.get(len(rows)) or leg or (0, 0, 0, 0, .3, .3)
    rows.append(f"\t{{'{act}', {x:.2f}f, {y:.2f}f, {w(h):.2f}f, {goal}, {tx:.1f}f, {ty_:.1f}f, {reach:.2f}f, {t:.2f}f, {{{l[0]:.2f}f, {l[1]:.1f}f, {'true' if l[2] else 'false'}, {l[3]:.1f}f, {l[4]:.3f}f, {l[5]:.3f}f}}}}, // {note}"); i += 1
out = '''#pragma once

#include "mlib/geometry.hpp"
#include "mlib/path.hpp"

// The 188 skills route. MADE BY docs/planner/make_code.py from docs/planner/skills188.plan: change the plan, not this file.
// 5 on Goal 2, 5 on Goal 3, 3 on the bottom-right short goal, 5 on the tall goal, park. Red side.
// No PROS in here, so tests/skills188_sim.cpp drives the same route on a computer.

struct PlanStep {
		char act; // H toggle, S score, G grab a line stack (claw), W grab a wall stack (claw), I intake a stack, L match load
		float x, y, heading; // where the robot stops
		int goal; // 0 Goal 2, 1 Goal 3, 2 tall, 3 left short, 4 bottom-right short
		float tx, ty, reach; // what it touches there, and how far that is from the robot's middle (+ behind, - in front)
		float planned; // s: when this step should be finished
		mlib::Leg leg; // how to drive here
		/** Which way it leaves / arrives: 1 forwards, -1 backwards. */
		int leaves() const { return act == 'H' || act == 'I' ? -1 : 1; }
		int arrives() const { return act == 'H' || act == 'I' ? 1 : -1; }
};

inline constexpr PlanStep SKILLS_188[] = {
''' + "\n".join(rows) + "\n};\ninline constexpr int SKILLS_188_COUNT = sizeof(SKILLS_188) / sizeof(PlanStep);\n"
open(OUT, "w").write(out); print(len(rows), "steps,", round(t, 2), "s")
