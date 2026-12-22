"""Writes rawp.json (the 3D video's data) from docs/awp_qualifier_route.py: python3 docs/video3d/make_awp.py
Then record it: node docs/video3d/record.js docs/video3d/rawp.json docs/awp-qualifier-3d.mp4"""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, "rawp.json")
sys.argv = ["x", "none"]; g = {}
exec(compile(open(os.path.join(HERE, "..", "awp_qualifier_route.py")).read(), "route", "exec"), g)
R, segs, FPS = g["R"], g["segs"], 60
D = json.load(open(OUT))
LOW = 0.0
# claw height when each piece lands: (goal, pieces already on it)
LAND = {("G2", 0): 2.8, ("G2", 1): 9.2, ("G2", 2): 15.7, ("BR", 1): 11.7, ("LS", 1): 11.7}
onto = {"G2": 0, "LS": 1, "BR": 1}
acts = {}; t = 0.0; seg_t = []
for d, fn, k, ph in segs:
    if ph == "act": acts[k] = (t, t + d)
    seg_t.append((t, d, fn, k)); t += d
total = t; events = []; carry = [(0, 1)]; lift = [(0.0, 1.5), (0.1, 1.5)]; piece = 1
for k, (a, b) in sorted(acts.items()):
    act, tgt = R[k][3], R[k][5]
    if act == "arm": events.append({"t": round(b, 3), "type": "toggle", "which": "L" if R[k][0] < -40 else "B"})
    elif act == "grab":
        events.append({"t": round(a + .03, 3), "type": "pickup", "target": tgt, "kind": 2, "act": "grab"}); carry.append((a + .03, 2)); piece = 2
    elif act == "score":
        n = onto[tgt]; onto[tgt] += 1; top = LAND[tgt, n]
        up = min(.75, a - lift[-1][0]); lift += [(a - up, lift[-1][1]), (a - .02, top + 1.6), (b - .06, top), (b + .02, top + .3), (b + .45, LOW)]
        old = next(e for e in D["events"] if e["type"] == "score" and e["goal"] == tgt and e["n"] == n); events.append({**old, "t": round(b - .06, 3), "piece": piece}); carry.append((b - .06, 0))
at = lambda pts, q: next((p + (r - p) * (0 if e == s else (q - s) / (e - s)) for (s, p), (e, r) in zip(pts, pts[1:]) if s <= q <= e), pts[-1][1])
lift.sort(key=lambda p: p[0])
P0, P1, GO, DUR = (36, -62.4), (36, -60.4), 0.3, 0.8  # partner (18 x 18 in, heading 0): start, where it parks, when it leaves, how long it takes
fr = {n: [] for n in ("x", "y", "h", "lift", "carry", "step")}; part = []
for f in range(int(total * FPS) + 2):
    q = min(f / FPS, total - 1e-6); s, d, fn, k = next(z for z in reversed(seg_t) if z[0] <= q)
    x, y, h = fn((q - s) / d if d else 1)
    for n, v in zip(fr, (x, y, h, at(lift, q), [c for w, c in carry if w <= q][-1], k)): fr[n].append(round(v, 3))
    u = min(1, max(0, (q - GO) / DUR)); u = u * u * (3 - 2 * u); part.append(round(P0[1] + (P1[1] - P0[1]) * u, 3))
D.update(total=total, frames=fr, events=events, steps=[r[4] for r in R], partner={"x": P0[0], "y": part, "size": 18})
json.dump(D, open(OUT, "w"))
if __name__ == "__main__": print(round(total, 2), "s,", len(events), "events")
