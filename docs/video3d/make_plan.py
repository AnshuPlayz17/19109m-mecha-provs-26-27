"""3D video data straight from a ROUGH plan of the rebuilt robot (docs/planner/new_robot, not a robot route, not simulated):
python3 docs/video3d/make_plan.py docs/planner/new_robot/video7.plan docs/video3d/rvideo7.json [top]
The plans start at the left wall; the video turns them over, so it starts at the bottom wall."""
import bisect, json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); FPS = 60; ACC, VMAX = 170, 62 # rough.cpp's own
FLIP = {"G2": "G3", "G3": "G2", "LS": "BR", "BR": "LS", "A": "D", "C": "B", "B": "C", "D": "A", "ML": "MB", "MB": "ML"}
NAME = {"G2": "Red Goal 2", "G3": "Red Goal 3", "TALL": "the middle goal", "LS": "the left short goal", "BR": "the bottom-right short goal"}
WHAT = {"B": "Wall stack beside Goal 3", "D": "Wall stack by the bottom-right short goal", "FS": "Center stack", "CS": "Corner stack", "ML": "Red-blue stack", "MB": "Red-blue stack"}
D = json.load(open(os.path.join(HERE, "rawp.json"))); D.pop("partner", None)
HIGH = {"G2": 3.25, "G3": 3.25, "LS": 5.77, "BR": 5.77, "TALL": 8.77}
SPOT = {**D["goals"], **D["stacks"], **D["mid"]}
def clock(s):
    """Travelled so far -> seconds for a drive of these lengths: speed up, cruise, brake."""
    L = s[-1]; v = min(VMAX, math.sqrt(L * ACC)) if L > 0 else 1; ta = v / ACC; la = v * ta / 2; tc = (L - 2 * la) / v
    return [math.sqrt(2 * q / ACC) if q < la else ta + (q - la) / v if q < L - la else 2 * ta + tc - math.sqrt(max(0, 2 * (L - q) / ACC)) for q in s]
rows, nodes, t, move = [], [], 0.0, None
for l in open(sys.argv[1]):
    w = l.split()
    if w[0] == "M": move = (float(w[2]), [[]])
    elif w[0] == "N":
        if move:
            whole, parts = move; parts = [p for p in parts if len(p) > 1]; own = []
            for p in parts: s = [q[3] - p[0][3] for q in p]; own.append(clock(s))
            k = whole / sum(o[-1] for o in own); t0 = t
            for p, o in zip(parts, own):
                rows += [(t0 + k * c, *q[:3]) for q, c in zip(p, o)]; t0 += k * o[-1]
            t += whole; assert abs(t0 - t) < 1e-6
        x, y, h, wait, act = map(float, w[4:9])
        name = FLIP.get(w[2], w[2]); nodes.append(dict(ty=w[1], name=name, a=t, b=t + wait + act, x=y, y=x)); t += wait + act; rows += [(nodes[-1]["a"], x, y, h), (t, x, y, h)]
    elif len(w) == 4 and move:
        q = [float(v) for v in w]
        if q[2] > 1e8: move[1].append([])
        else: move[1][-1].append(q)
total = t
R = [] # turned over, and the heading without jumps
for q, x, y, h in rows:
    h = 90 - h
    if R: h = R[-1][3] + (h - R[-1][3] + 180) % 360 - 180
    R.append((q, y, x, h))
on = {"LS": 1, "BR": 1, "TALL": 1}; own = {"BR": 1, "LS": 1}; ev, steps, carry, lift, reach = [], [], [(0, 1)], [(0, 1.5)], [(0, 7.97)]
halves, wait, kind, turned = 0, {"left": 1}, 1, set()
for i, n in enumerate(nodes):
    g = n["name"]
    if n["ty"] in "ST":
        which = "B" if n["ty"] == "S" else "L"; turned.add(which)
        pts = 1 if which == "B" else wait["left"]; ev.append(dict(t=n["b"], type="toggle", which=which, pts=pts, label="BOTTOM TOGGLE" if which == "B" else "LEFT TOGGLE")); halves += pts
        steps.append(f"Turn the {'bottom' if which == 'B' else 'left'} toggle to red"); continue
    d = math.dist((n["x"], n["y"]), SPOT[g]); reach += [(max(reach[-1][0], n["a"] - .35), reach[-1][1]), (n["a"], d), (n["b"], d), (n["b"] + .35, 7.97)]
    if n["ty"] == "G":
        k = on.get(g, 0); on[g] = k + 1; up = HIGH[g] + (0 if k == 0 else 5.9 + 6.5 * (k - 1)) + 1.2; rel = n["b"] - .06
        a = max(lift[-1][0], n["a"] - up / 40 - .1); lift += [(a, lift[-1][1]), (max(a, n["a"]), up), (rel, up - 1.2), (rel + .06 + up / 40, 0)]
        pts = 1 if g != "LS" or "L" in turned else 0
        if not pts: wait["left"] += 1
        halves += pts; ev.append(dict(t=rel, type="score", goal=g, n=k, pts=pts, piece=kind, **({} if pts else {"label": "COUNTS AFTER THE TOGGLE"}))); carry.append((rel, 0)); steps.append(("Preload" if i == 1 else "Score") + f" on {NAME[g]}")
    else:
        kind = 3 if g in ("ML", "MB") else 2; q = n["b"] - .03; ev.append(dict(t=q, type="pickup", target=g, kind=kind, act="grab", pts=0)); carry.append((q, kind)); lift += [(n["b"], 0), (n["b"] + .1, 1.5)]; steps.append(WHAT[g])
def mix(P, q):
    k = bisect.bisect_right([p[0] for p in P], q); lo, hi = P[max(0, k - 1)], P[min(k, len(P) - 1)]
    u = 0 if hi[0] <= lo[0] else min(1, (q - lo[0]) / (hi[0] - lo[0])); return [a + (b - a) * u for a, b in zip(lo[1:], hi[1:])]
fr = {k: [] for k in ("x", "y", "h", "lift", "reach", "carry", "step")}
for f in range(int(total * FPS) + 2):
    q = min(f / FPS, total); x, y, h = mix(R, q)
    for k, v in zip(fr, (round(x, 3), round(y, 3), round(h, 2), round(max(0, mix(lift, q)[0]), 2), round(mix(reach, q)[0], 2), [c for w, c in carry if w <= q][-1], min(len(nodes) - 1, bisect.bisect_right([n["b"] for n in nodes], q)))): fr[k].append(v)
good = sum(v >= 2 for g, v in on.items())
D.update(title="AWP copied from the video · rough plan" + (" · from above" if "top" in sys.argv else ""), total=total, fps=FPS, frames=fr, events=sorted(ev, key=lambda e: e["t"]), steps=steps, limit=15.0, phase="AUTONOMOUS", robot="new",
         toggled={}, count="HALVES", most=8, view="top" if "top" in sys.argv else "", summary=f"7 halves · 4 goals with 2 pieces · {total:.1f} s (0.5 s over)")
y = json.load(open(os.path.join(HERE, "rA1.json")))["partner"]["y"]; n = len(fr["x"]) # the partner only leaves its wall
D["partner"] = {"x": (y + [y[-1]] * n)[:n], "y": 36}
assert halves == 7 and len(steps) == len(nodes)
json.dump(D, open(sys.argv[2], "w")); print(f"{total:.2f} s, {halves} halves,", on, [(s, round(k["b"], 1)) for s, k in zip(steps, nodes)])
