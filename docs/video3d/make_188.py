"""Turns a finished 188 plan (docs/planner/refine.cpp writes it) into the 3D video's data, and checks it again
on its own (time, scoring rules, crashes): python3 docs/video3d/make_188.py docs/planner/skills188.plan docs/video3d/r188f.json"""
import json, math, os, sys
PLAN, OUT = sys.argv[1], sys.argv[2]
HERE = os.path.dirname(os.path.abspath(__file__)); FPS = 60; T = 23.8; W = 71.4
VF, AC, BK, SETTLE = 74.0, 190.0, 190.0, 0.02
D = json.load(open(os.path.join(HERE, "r188y.json")))
GOALS = {**D["goals"], "b1": [T, 2 * T]}
# ---- read the plan: nodes and the drives between them ----
nodes, moves, it = [], [], iter(open(PLAN).read().splitlines()); next(it)
for line in it:
    q = line.split()
    if q[0] == "N": nodes.append(dict(ty=q[1], id=q[2], mode=int(q[3]), x=float(q[4]), y=float(q[5]), h=float(q[6]), wait=float(q[7]), act=float(q[8])))
    else:
        segs = [[]]
        for _ in range(int(q[1])):
            r = [float(v) for v in next(it).split()]
            if r[2] > 1e8: segs.append([])
            else: segs[-1].append(r)
        a = nodes[-1]; start = (a["x"], a["y"], a["h"])
        out = []
        for s in segs:
            if s: out.append([[*start, 0.0]] + s); start = tuple(s[-1][:3])
        moves.append((float(q[2]), int(q[3]), out))
# ---- motor model: distance after t seconds of a stop-to-stop drive (outside wheels) ----
K = AC / VF
go = lambda t: VF * (t - (1 - math.exp(-K * t)) / K)
v = lambda t: VF * (1 - math.exp(-K * t))
def profile(L):
    lo, hi = 0.0, 12.0
    for _ in range(60):
        m = (lo + hi) / 2
        if go(m) + v(m) ** 2 / (2 * BK) < L: lo = m
        else: hi = m
    ta, vp = lo, v(lo); tb = vp / BK
    return ta + tb + SETTLE, lambda t: go(t) if t < ta else min(L, go(ta) + vp * min(t - ta, tb) - BK * min(t - ta, tb) ** 2 / 2)
def along(seg, s):
    lo, hi = 0, len(seg) - 1
    while hi - lo > 1:
        m = (lo + hi) // 2
        if seg[m][3] <= s: lo = m
        else: hi = m
    a, b = seg[lo], seg[hi]; u = 0 if b[3] == a[3] else min(1, max(0, (s - a[3]) / (b[3] - a[3])))
    dh = (b[2] - a[2] + 180) % 360 - 180
    return a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, a[2] + dh * u
# ---- timeline ----
NAME = {"G2": "Red Goal 2", "G3": "Red Goal 3", "TALL": "the tall goal", "LS": "the left short goal", "BR": "the bottom-right short goal"}
WHERE = {"A": "wall stack by the left short goal", "C": "wall stack beside Red Goal 2", "B": "wall stack under Red Goal 3", "D": "bottom wall stack on the blue side",
         "FS": "red line stack", "CS": "red corner line stack", "FS2": "blue line stack", "CS2": "blue corner line stack", "T": "top wall stack (left)",
         "T2": "top wall stack (right)", "R2": "right wall stack (top)", "X0": "right wall stack (bottom)"}
GH = {"G2": 3.25, "G3": 3.25, "TALL": 8.77, "LS": 5.77, "BR": 5.77}
t = 0.0; line_ = []; events = []; carry = [(0, 1)]; lift = [(0.0, 1.5)]; steps = ["Preload in the claw, intake flips the left wall toggle"]; on = {}; taken = {}; held = "bare"; loads = 0
for i, n in enumerate(nodes):
    if i:
        T0 = t; dur, pen, segs = moves[i - 1]
        for s in segs:
            d, f = profile(s[-1][3]); line_.append((t, d, s, f, i)); t += d
        t += .3 * bin(pen).count('1')  # pushes a loose midfield pin: allow time
        assert abs(t - T0 - dur) < .02, (i, t - T0, dur)
        t += n["wait"]
        if n["ty"] == "G":
            k = on.get(n["id"], 0); top = GH[n["id"]] + (0 if k == 0 else 5.9 + 6.5 * (k - 1))
            assert (k == 0) == (held == "bare") and k < 6, ("scoring rule", i, n["id"], k, held)
            tb = t + n["act"]; up = max(.3, (top + 1.2) / 30); a = max(lift[-1][0], t - up)
            lift += [(a, lift[-1][1]), (t, top + 1.2), (tb - .06, top), (tb, top + .2), (tb + max(.3, top / 40), 0)]
            events.append({"t": round(tb - .06, 3), "type": "score", "goal": n["id"], "n": k, "pts": 10, "piece": 1 if held == "bare" else 2}); carry.append((tb - .06, 0)); on[n["id"]] = k + 1
            steps.append(f"Back onto {NAME[n['id']]}: piece {k + 1} of {sum(z['id'] == n['id'] for z in nodes)}"); held = None
        elif n["ty"] in "PL":
            assert held is None; tb = t + n["act"]; held = "bare" if n["id"] == "bare" else "stack"
            if n["ty"] == "L": loads += 1; tgt, act = None, "load"; steps.append(f"Loader: load {loads} ({'bare pin' if held == 'bare' else 'stack'})")
            else: tgt = n["id"]; assert tgt not in taken; taken[tgt] = tb; act = "intake" if n["mode"] else "grab"; steps.append(("Drive forward, INTAKE the " if n["mode"] else "Back onto the ") + WHERE[tgt])
            events.append({"t": round(tb - .05, 3), "type": "pickup", "target": tgt, "kind": 1 if held == "bare" else 2, "act": act}); carry.append((tb - .05, 1 if held == "bare" else 2))
        else: steps.append("Bottom wall toggle: intake flips it red"); events.append({"t": round(t + n["act"], 3), "type": "toggle", "which": "B"})
    else: events.append({"t": round(n["act"], 3), "type": "toggle", "which": "L"})
    line_.append((t, n["act"], None, (n["x"], n["y"], n["h"]), i)); t += n["act"]
total = t; e = nodes[-1]; assert loads <= 7 and abs(e["x"]) + abs(e["y"]) < T, "not parked"
def pose(q):
    s, d, seg, f, i = next(z for z in reversed(line_) if z[0] <= q)
    return (*(f if seg is None else along(seg, f(q - s))), i)
def at(q):
    lo = [p for p in lift if p[0] <= q][-1]; hi = next((p for p in lift if p[0] > q), lo)
    return lo[1] if hi[0] == lo[0] else lo[1] + (hi[1] - lo[1]) * (q - lo[0]) / (hi[0] - lo[0])
# ---- crash check on its own: the robot's box (13 x 14.5) every 1/240 s ----
near = {}
def gap(o, x, y, h):
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h)); dx, dy = o[0] - x, o[1] - y
    return math.hypot(max(abs(dx * c - dy * s) - 6.5, 0), max(abs(dx * s + dy * c) - 7.25, 0))
def note(k, v, q):
    if v < near.get(k, (99,))[0]: near[k] = (round(v, 2), round(q, 2))
for f in range(int(total * 240)):
    q = f / 240; x, y, h, _ = pose(q); c, s = abs(math.cos(math.radians(h))), abs(math.sin(math.radians(h)))
    note("wall", W - max(abs(x) + 6.5 * c + 7.25 * s, abs(y) + 6.5 * s + 7.25 * c), q)
    for k, g in GOALS.items(): note("goal " + k, gap(g, x, y, h) - (4.5 if k == "TALL" else 3.5), q)
    for k, p in D["stacks"].items():
        if q < taken.get(k, 1e9) - .05:
            side = abs((p[0] - x) * math.cos(math.radians(h)) - (p[1] - y) * math.sin(math.radians(h)))
            if side > 3 or nodes[pose(q)[3]]["id"] != k: note("stack " + k, gap(p, x, y, h) - 1.6, q)  # its own pickup may touch it with the middle
    for k in range(4): p = [(-T, T), (T, -T), (-2 * T, 2 * T), (2 * T, -2 * T)][k]; note(f"cluster {k}", gap(p, x, y, h) - 5.9, q)
    for k, p in D["mid"].items(): note("mid pin " + k, gap(p, x, y, h) - 1, q)
hit = {k: a for k, a in near.items() if a[0] < 0}; pts = 10 * sum(on.values()) + 8
print(f"{total:.2f} s, {pts} points, goals {on}, loads {loads}"); print("closest:", dict(sorted(near.items(), key=lambda z: z[1][0])[:9])); print("TOUCHES:", hit or "nothing")
events.append({"t": total, "type": "park", "pts": 8})
fr = {k: [] for k in ("x", "y", "h", "lift", "carry", "step")}; prev = None
for f in range(math.ceil(total * FPS) + 1):
    q = min(f / FPS, total - 1e-6); x, y, h, i = pose(q)
    if prev is not None: h = prev + (h - prev + 180) % 360 - 180
    prev = h
    for k, val in zip(fr, (round(x, 3), round(y, 3), round(h, 2), round(at(q), 2), [c for w, c in carry if w <= q][-1], i)): fr[k].append(val)
D.update(title="Skills 188 · 5 on the tall goal", total=total, frames=fr, events=sorted(events, key=lambda z: z["t"]), steps=steps)
json.dump(D, open(OUT, "w"))
