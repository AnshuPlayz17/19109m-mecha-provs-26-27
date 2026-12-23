"""Turns a finished plan into the robot's route table: python3 docs/planner/make_code.py A1 (reads A1.plan and A1.legs, writes include/routes/A1.hpp)
or: make_code.py A1 other.plan other.hpp. B1 to B5 are L1 to L5 turned over to the other half of our side."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); T = 23.8
RUN = sys.argv[1]; FROM = RUN.replace("B", "L"); FLIP = FROM != RUN # the field is the same on both sides of our diagonal
PLAN = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, f"{FROM}.plan"); OUT = sys.argv[3] if len(sys.argv) > 3 else os.path.join(HERE, "..", "..", "include", "routes", f"{RUN}.hpp")
# grip: how fast it takes curves (in/s^2 sideways), cruise: top speed (in/s, 74 = all it has), match auto, zones it stays out of
GRIP, CRUISE, MATCH, ZONES = {"188": (55, 74, 0, "0"), "183": (42, 74, 0, "0"), "A5": (30, 45, 1, "zone::OUR_SIDE | zone::LEFT_HALF")}.get(RUN) or \
    (55 if RUN[0] == "A" else 45, 74, 1, "zone::OUR_SIDE | zone::" + {"A": "PARTNER_CORNER", "L": "LEFT_HALF", "B": "BOTTOM_HALF"}[RUN[0]])
NAME = {"G2": "Goal 2", "G3": "Goal 3", "TALL": "the tall goal", "LS": "the left short goal", "BR": "the bottom-right short goal"}
GOAL = {"G2": (0, -2*T, -T, 11.35), "G3": (1, -T, -2*T, 11.35), "TALL": (2, 0, 0, 12.35), "LS": (3, -2*T, T, 11.35), "BR": (4, T, -2*T, 11.35)}
STACK = {"A": (-69.5, 24), "C": (-69.5, -24), "FS": (-T, -T), "CS": (-2*T, -2*T), "B": (-24, -69.5), "D": (24, -69.5), "R2": (69.5, 24), "FS2": (T, T),
         "CS2": (2*T, 2*T), "T2": (24, 69.5), "T": (-24, 69.5), "X0": (69.5, -24), "ML": (-T, 0), "MB": (0, -T)} # ML, MB: on the corners of the midfield tape, red half up (5 points)
PIN = {k + s: (x + a, y + b) for k, x, y in (("KB", T, -T), ("KL", -T, T)) for s, a, b in (("W", -5, 0), ("E", 5, 0), ("S", 0, -5), ("N", 0, 5))} # cluster pins
lines = open(PLAN).read().splitlines()[1:]
# curves changed by smooth.cpp, if it ran
LEGS = PLAN.replace(".plan", ".legs"); legs = {}; POSE = {}
if os.path.exists(LEGS):
    for a in open(LEGS): a = a.split(); legs[int(a[0])] = (float(a[1]), float(a[2]), int(a[3]), float(a[4]), float(a[5]), float(a[6])); POSE[int(a[0])] = tuple(map(float, a[7:11]))
rows, i, t, leg, h, load, on = [], 0, 0.0, None, 0.0, 0, {}
AT = {v[1:3]: (k,) + v for k, v in GOAL.items()}; NAMES = {v: k for k, v in STACK.items()}; PINS0 = {"TALL": 1, "LS": 1, "BR": 1} if MATCH else {}; on = dict(PINS0)
w = lambda a: (a + 180) % 360 - 180
while i < len(lines):
    q = lines[i].split()
    if q[0] == "M":
        t += float(q[2]); e, bend, spin, to, k1, k2 = float(q[4]), float(q[5]), int(q[6]), float(q[7]), float(q[8]), float(q[9])
        leg = (round(e, 2) if e > .2 else 0, round(w(h + bend), 1) if e > .2 else 0, spin, round(w(to), 1) if spin else 0, round(k1, 3), round(k2, 3)); i += 1 + int(q[1]); continue
    ty, who, mode, x, y, h = q[1], q[2], int(q[3]), float(q[4]), float(q[5]), float(q[6]); t += float(q[7]) + float(q[8]); goal, tx, ty_, reach, note = -1, 0, 0, 0, ""
    if ty in "ST": act, note = "H", "left toggle (start)" if ty == "S" else "bottom toggle"
    elif ty == "E": act, note = "M", "move out"
    elif ty == "G": act = "S"; goal, tx, ty_, reach = GOAL[who]; on[who] = on.get(who, 0) + 1; note = f"{who} piece {on[who]}"
    elif ty == "L": act = "L"; load += 1; note = f"load {load}: {'BARE PIN' if who == 'bare' else 'stack'}"
    elif who in PIN: act = "C"; tx, ty_ = PIN[who]; reach = -9.45; note = f"cluster pin {who}"
    else: act = "I" if mode else ("W" if max(map(abs, STACK[who])) > 60 else "G"); tx, ty_ = STACK[who]; reach = -9.45 if mode else 11.35; note = f"stack {who}"
    if len(rows) in POSE: x, y, h, t = POSE[len(rows)]
    l = legs.get(len(rows)) or leg or (0, 0, 0, 0, .3, .3)
    raw = h # the next leg starts from the heading that is not turned over
    if FLIP:
        x, y, h, tx, ty_ = y, x, 90 - h, ty_, tx; l = (l[0], w(90 - l[1]) if l[0] > .2 else 0, l[2], w(90 - l[3]) if l[2] else 0, l[4], l[5])
        if act == "S": n = on[who]; who, goal = AT[tx, ty_][:2]; note = f"{who} piece {n}"
        elif act == "H": note = "bottom toggle (start)" if ty == "S" else "left toggle"
        elif (tx, ty_) in NAMES: note = f"stack {NAMES[tx, ty_]}"
    rows.append(f"\t{{'{act}', {x:.2f}f, {y:.2f}f, {w(h):.2f}f, {goal}, {tx:.1f}f, {ty_:.1f}f, {reach:.2f}f, {t:.2f}f, {{{l[0]:.2f}f, {l[1]:.1f}f, {'true' if l[2] else 'false'}, {l[3]:.1f}f, {l[4]:.3f}f, {l[5]:.3f}f}}}}, // {note}"); i += 1; h = raw
SWAP = {"G2": "G3", "G3": "G2", "LS": "BR", "BR": "LS", "TALL": "TALL"}
counts = ", ".join(f"{n} on {NAME[SWAP[g] if FLIP else g]}" for g, n in on.items() if n > PINS0.get(g, 0))
out = f'''#pragma once

#include "../plan_step.hpp"

// The {RUN} route. MADE BY docs/planner/make_code.py from docs/planner/{FROM}.plan and .legs: change those, not this file.
// {counts}{" (with the pin the neutral goals start with)" if MATCH else ", park"}. Red side.

inline constexpr PlanStep STEPS_{RUN}[] = {{
''' + "\n".join(rows) + f'\n}};\ninline constexpr PlannedRun RUN_{RUN} {{"{RUN}", STEPS_{RUN}, sizeof(STEPS_{RUN}) / sizeof(PlanStep), {GRIP}, {CRUISE}, {"true" if MATCH else "false"}, {len(rows) - (2 if RUN == "A2" else 0)}, {ZONES}}};\n'
open(OUT, "w").write(out); print(RUN, len(rows), "steps,", round(t, 2), "s")

# the list of all runs for the picker and the tests, from runs.txt
def runs():
    for l in open(os.path.join(HERE, "runs.txt")):
        if l.strip() and l[0] != "#":
            name, label, _ = [q.strip() for q in l.split("|")]
            for n in [name] + [name.replace("L", "B")] * (name[0] == "L"): yield n, ("S" if name[0] == "1" else "") + f"{n}: {label}"
ALL = list(runs())
if len(sys.argv) <= 3:
    done = [q for q in ALL if os.path.exists(os.path.join(HERE, "..", "..", "include", "routes", f"{q[0]}.hpp"))]
    open(os.path.join(HERE, "..", "..", "include", "routes", "all.hpp"), "w").write("#pragma once\n\n// Every planned run. MADE BY docs/planner/make_code.py from docs/planner/runs.txt.\n" + "".join(f'#include "{n}.hpp"\n' for n, _ in done) +
        "\n#define FOR_EACH_RUN(X) \\\n" + " \\\n".join(f'\tX({n}, "{label}")' for n, label in done) + "\n")
