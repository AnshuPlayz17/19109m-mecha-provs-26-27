"""Exports a planned skills route as frame-by-frame data for the 3D video (skills_3d_video.js).
Usage: python3 skills_export.py <route_script.py> <out.json> "<title>" """
import json, math, sys
ROUTE, OUT, TITLE = sys.argv[1], sys.argv[2], sys.argv[3]
src = open(ROUTE).read()
src = src[:src.index('# ---- static field layer')] if '# ---- static field layer' in src else src[:src.index('HOLD = 3.0')]
sys.argv = ['x', 'none']
G = {}
exec(compile(src, 'route', 'exec'), G)
R, segs, TOTAL = G['R'], G['segs'], G['TOTAL']
T = G['T']; FPS = 60
seg_t = []; acc = 0
for dur, fn, i, ph in segs:
    seg_t.append((acc, dur, fn, i, ph)); acc += dur
step_done, step_start, drive_span = {}, {}, {}
for a, dur, fn, i, ph in seg_t:
    step_start.setdefault(i, a)
    step_done[i] = a + dur
    if ph in ("drive", "turn"):
        s0, s1 = drive_span.get(i, (a, a + dur)); drive_span[i] = (min(s0, a), max(s1, a + dur))
GOALH = {"G2": 3.25, "G3": 3.25, "LS": 5.77, "TS": 5.77, "BR": 5.77, "TALL": 8.77}
def stack_top(g, n): return GOALH[g] if n <= 0 else GOALH[g] + 5.9 + 6.5 * (n - 1)
import os
PRE = {k.split(':')[0]: int(k.split(':')[1]) for k in os.environ.get('PREPINS', '').split(',') if k}
# lift keyframes: height of the bottom of the held piece above the floor
keys = [(0.0, 1.5)]
onGoal = dict(PRE)  # goals that start with a pin
events = []
carry_keys = [(0.0, 1)]  # 0 none, 1 bare pin, 2 stack
for i, r in enumerate(R):
    if i == 0: continue
    act = r[3]
    t0, t1 = drive_span.get(i, (step_start.get(i, 0), step_start.get(i, 0)))
    td = step_done.get(i, t1)
    if act in ("score", "tall"):
        g = r[5]; n = onGoal.get(g, 0)
        top = stack_top(g, n) + 1.2
        keys += [(t0, keys[-1][1]), (t0 + 0.75 * max(0.2, t1 - t0), top), (t1 + 0.35 * (td - t1), top), (t1 + 0.7 * (td - t1), top - 1.2)]
        onGoal[g] = n + 1
        pts = 5 if "red side up" in r[4] else 10
        piece = carry_keys[-1][1]
        events.append({"t": t1 + 0.7 * (td - t1), "type": "score", "goal": g, "n": n, "pts": pts, "piece": piece})
        carry_keys.append((t1 + 0.7 * (td - t1), 0))
        keys += [(td + 0.6, 0.0)]
    elif act in ("grab", "intake", "load", "pick"):
        keys += [(t0, keys[-1][1]), (t0 + 0.6 * max(0.2, t1 - t0), 0.0), (td, 0.0), (td + 0.4, 2.0)]
        tgt = r[5]
        if act == "load": kind = 1 if "bare" in r[4] else 2
        else: kind = 2 if tgt in G['STACKS'] else (3 if tgt in G['MID'] else 1)
        events.append({"t": td - 0.1, "type": "pickup", "target": tgt, "kind": kind, "act": act})
        carry_keys.append((td - 0.1, kind))
    if r[3] in (None, "arm", "stop") and ("toggle flips" in r[4].lower() or "left toggle red" in r[4].lower()):
        w = "B" if "bottom" in r[4].lower() else ("L" if "left" in r[4].lower() else "T")
        events.append({"t": td if r[3] == "arm" else t1, "type": "toggle", "which": w})
import os
if not os.environ.get("NOPARK"): events.append({"t": TOTAL, "type": "park", "pts": 8})
keys.sort(key=lambda k: k[0])
def lift_at(t):
    if t <= keys[0][0]: return keys[0][1]
    for (a, va), (b, vb) in zip(keys, keys[1:]):
        if a <= t <= b:
            u = 0 if b == a else (t - a) / (b - a); u = u * u * (3 - 2 * u)
            return va + (vb - va) * u
    return keys[-1][1]
def carry_at(t):
    c = carry_keys[0][1]
    for a, v in carry_keys:
        if t >= a: c = v
    return c
def pose_at(t):
    t = min(max(t, 0), TOTAL)
    for a, dur, fn, i, ph in seg_t:
        if t <= a + dur:
            u = 0 if dur == 0 else (t - a) / dur
            return fn(min(1, max(0, u))), i
    a, dur, fn, i, ph = seg_t[-1]; return fn(1), i
frames = {"x": [], "y": [], "h": [], "lift": [], "carry": [], "step": []}
n = int(math.ceil(TOTAL * FPS)) + 1
prev_h = None
for f in range(n):
    t = f / FPS
    (x, y, h), i = pose_at(t)
    if prev_h is not None:  # unwrap heading so it never spins the long way
        while h - prev_h > 180: h -= 360
        while h - prev_h < -180: h += 360
    prev_h = h
    frames["x"].append(round(x, 3)); frames["y"].append(round(y, 3)); frames["h"].append(round(h, 2))
    frames["lift"].append(round(lift_at(t), 2)); frames["carry"].append(carry_at(t)); frames["step"].append(i)
stacks = {k: list(v) for k, v in G['STACKS'].items()}
for i, p in enumerate([(69.5, -24)]): stacks.setdefault(f"X{i}", list(p))
for p in [(69.5, 24), (24, 69.5)]:
    if tuple(p) not in [tuple(v) for v in stacks.values()]: stacks[f"X{len(stacks)}"] = list(p)
pins = {k: list(v) for k, v in G['CPINS'].items()}
for ox, oy in [(0, 0), (5, 0), (-5, 0), (0, 5), (0, -5)]: pins.setdefault(f"BRC{ox}{oy}", [2 * T + ox, -2 * T + oy])
out = {"limit": float(os.environ.get("LIMIT", 60)), "phase": os.environ.get("PHASE", "ROBOT SKILLS"),
       "prePins": {k.split(":")[0]: int(k.split(":")[1]) for k in os.environ.get("PREPINS", "").split(",") if k},
       "summary": os.environ.get("SUMMARY", ""), "title": TITLE, "total": TOTAL, "fps": FPS, "frames": frames, "events": events,
       "steps": [r[4] for r in R], "stacks": stacks, "pins": pins, "mid": {k: list(v) for k, v in G['MID'].items()},
       "goals": {**{k: list(v) for k, v in G['GOALS'].items()}, "RS": [2 * T, -T]}, "clusters": [list(v) for v in G['CL'].values()]}
json.dump(out, open(OUT, "w"))
print(OUT, round(TOTAL, 1), "s", sum(e.get("pts", 0) for e in events if e["type"] in ("score", "park")), "pts", n, "frames")
