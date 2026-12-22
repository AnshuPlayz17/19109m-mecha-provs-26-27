"""Puts three MADE-UP runs of A1 into replay.html ("Try an example"). They are the plan plus invented delays and
drift, not real robot data. python3 tools/make_example.py"""
import json, math, pathlib, random, re, sys
root = pathlib.Path(__file__).resolve().parent.parent
g = {}; argv = sys.argv; sys.argv = ["x", "none"]
exec(compile((root / "docs/awp_qualifier_route.py").read_text(), "route", "exec"), g); sys.argv = argv
acts = {"score": "S", "grab": "G", "arm": "H"}; R = g["R"]; random.seed(4); out = []
for run, late in enumerate(({6: .3, 12: .5}, {6: .1, 3: .2}, {12: .25, 14: .4}), 1):
    dx, dy = random.uniform(-.6, .6), random.uniform(-.6, .6); t = plan_t = 0; pts = []; arrive = {}; done = {}; plan = {}
    for d, fn, k, ph in g["segs"]:
        D = d + (late.get(k, 0) if ph == "drive" else 0)
        for m in range(max(1, round(D / .06))):
            x, y, h = fn(m / max(1, round(D / .06))); f = min(1, k / 14)
            pts.append(f"p,{round((t + D * m / max(1, round(D / .06))) * 1000)},{x + dx * f:.1f},{y + dy * f:.1f},{(h + 180) % 360 - 180:.0f},{max(0, k - 1)},1,0")
        if ph == "act": arrive.setdefault(k, t)
        t += D; plan_t += d; done[k] = t; plan[k] = plan_t
    rows = [f"run,{run},A1 example (made up),RED,48,95"]
    for i in range(1, len(R)):
        rows.append(f"step,{i-1},{acts.get(R[i][3], 'M')},{R[i][0]:.1f},{R[i][1]:.1f},{R[i][2]:.1f},{plan[i]:.2f},{round(arrive.get(i, done[i]) * 1000)},{round(done[i] * 1000)}")
    out.append("\n".join(rows + pts + ["report,Made-up run for trying the page", f"end,{len(R)-1},{len(pts)}"]))
p = root / "tools/replay.html"; s = p.read_text()
p.write_text(re.sub(r"/\*EXAMPLE\*/.*?/\*END\*/", lambda _: "/*EXAMPLE*/" + json.dumps(out) + "/*END*/", s, flags=re.S)); print("ok", len(p.read_text()) // 1024, "KB")
