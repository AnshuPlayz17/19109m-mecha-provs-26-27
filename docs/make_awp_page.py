"""Puts the route, the partner robot and the live gap between them into docs/awp-route.html
(run docs/video3d/make_run.py A1 first): python3 docs/make_awp_page.py"""
import json, math, os, re
HERE = os.path.dirname(os.path.abspath(__file__)); D = json.load(open(os.path.join(HERE, "video3d", "rA1.json"))); F, P = D["frames"], D["partner"]
def rect(x, y, h, w, l):
    s, c = math.sin(math.radians(h)), math.cos(math.radians(h)); return [(x + a * c + b * s, y - a * s + b * c) for a, b in ((-w, -l), (w, -l), (w, l), (-w, l))]
def seg(p, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]; u = max(0, min(1, ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / (vx * vx + vy * vy))); return math.hypot(p[0] - a[0] - u * vx, p[1] - a[1] - u * vy)
def gap(A, B): return min(seg(p, Y[i - 1], Y[i]) for X, Y in ((A, B), (B, A)) for p in X for i in range(4))  # they never overlap here
def one(i):
    x, y, h, p = F["x"][i], F["y"][i], F["h"][i], rect(P["x"], P["y"][i], 0, 9, 9); s, c = math.sin(math.radians(h)), math.cos(math.radians(h))
    return min(gap(rect(x, y, h, 6.5, 7.25), p), gap(rect(x - 10.5 * s, y - 10.5 * c, h, 2.5, 3.5), p))
I = range(0, len(F["x"]), 3); gaps = [round(one(i), 1) for i in I]
data = {"fps": 20, "x": [round(F["x"][i], 1) for i in I], "y": [round(F["y"][i], 1) for i in I], "h": [round(F["h"][i], 1) for i in I], "carry": [F["carry"][i] for i in I], "step": [F["step"][i] for i in I],
        "py": [round(P["y"][i], 1) for i in I], "px": P["x"], "gap": gaps, "steps": D["steps"], "events": [{k: e[k] for k in ("t", "type", "goal", "target", "which", "piece") if k in e} for e in D["events"]]}
p = os.path.join(HERE, "awp-route.html"); t = open(p).read()
t, n = re.subn(r"/\*DATA\*/.*?/\*END\*/", lambda m: "/*DATA*/" + json.dumps(data, separators=(",", ":")) + "/*END*/", t, flags=re.S); assert n == 1
open(p, "w").write(t); print("closest the two robots get:", min(gaps), "in at", round(gaps.index(min(gaps)) / 20, 1), "s")
