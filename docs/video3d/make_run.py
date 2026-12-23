"""3D video data of a skills run, from the SIMULATED robot driving the real route table and follower:
g++ -std=c++20 -O2 -DRUN=183 tests/skills_sim.cpp -o sim && ./sim frames run.txt && python3 docs/video3d/make_run.py 183 run.txt docs/video3d/r183s.json"""
import bisect, json, os, re, sys
HERE = os.path.dirname(os.path.abspath(__file__)); FPS = 60
RUN = sys.argv[1]
INFO = {"183": ("Skills 183 · safe run", ""), "188": ("Skills 188 · max 5 per goal", ""), "A1": ("A1 · AWP alone", "7 halves on 3 goals · both toggles"), "A2": ("A2 · Most points", "8 halves on 3 goals · both toggles"),
        "A5": ("A5 · Short safe", "4 halves on 2 goals · left toggle"),
        **{s + k: (f"{s}{k} · {n}", f"{h} · {w} toggle") for s, w in (("L", "left"), ("B", "bottom")) for k, n, h in (("1", "Preload", "1 half"), ("2", "4 on the alliance goal", "4 halves on 1 goal"), ("3", "Line stacks", "3 halves on 1 goal"), ("4", "Walls + lines", "6 halves on 2 goals"))}}[RUN]
MATCH = RUN[0] in "ALB"
D = json.load(open(os.path.join(HERE, "rawp.json" if MATCH else "r188y.json"))) # the field
notes = re.findall(r"^\t\{'.*// (.*)$", open(os.path.join(HERE, "..", "..", "include", "routes", f"{RUN}.hpp")).read(), re.M)
F, E = [], []
for l in open(sys.argv[2]):
    q = l.split()
    if q[0] == "F": F.append([float(v) for v in q[1:5]] + [int(q[5])])
    else: E.append(dict(i=int(q[1]), act=q[2], goal=int(q[3]), x=float(q[4]), y=float(q[5]), a=float(q[6]), b=float(q[7]), up=float(q[8])))
GOAL = ["G2", "G3", "TALL", "LS", "BR"]; NAME = ["Red Goal 2", "Red Goal 3", "the tall goal", "the left short goal", "the bottom-right short goal"]
WHERE = {"A": "wall stack by the left short goal", "C": "wall stack beside Red Goal 2", "B": "wall stack under Red Goal 3", "D": "bottom wall stack on the blue side", "FS": "red line stack", "CS": "red corner line stack",
         "FS2": "blue line stack", "CS2": "blue corner line stack", "T": "top wall stack (left)", "T2": "top wall stack (right)", "R2": "right wall stack (top)", "X0": "right wall stack (bottom)", "ML": "stack on the left corner of the midfield tape", "MB": "stack on the bottom corner of the midfield tape"}
total = E[-1]["b"]; last = [e["goal"] for e in E] + [3, 4] * MATCH; on = {3: 1, 4: 1} if MATCH else {}; ev, carry, lift, steps = [], [(0, 1)], [(0, 1.5)], []; kind = 1; worth = 10; loads = 0
for e, note in zip(E, notes):
    if e["act"] == "H":
        ev.append({"t": e["b"], "type": "toggle", "which": "L" if (e["i"] == 0) != (RUN[0] == "B") else "B"}); steps.append(f"Preload in the claw, intake flips the {'bottom' if RUN[0] == 'B' else 'left'} toggle" if e["i"] == 0 else "Bottom wall toggle: intake flips it red")
    elif e["act"] == "M": steps.append("Move out a little")
    elif e["act"] == "S":
        g = e["goal"]; n = on.get(g, 0); on[g] = n + 1; t = e["b"] - .06; assert (n == 0) == (kind == 1), "a bare pin goes first"
        a = max(lift[-1][0], e["b"] - .2 - e["up"] / 30 - .1); lift += [(a, lift[-1][1]), (max(a, e["b"] - .2), e["up"]), (t, e["up"] - 1.2), (e["b"] + e["up"] / 40, 0)]
        ev.append({"t": t, "type": "score", "goal": GOAL[g], "n": n, "pts": worth, "piece": kind}); carry.append((t, 0)); steps.append(f"Back onto {NAME[g]}: piece {n + 1} of {last.count(g)}")
    else:
        t = e["b"] - .03; key = note.split()[-1] if e["act"] != "L" else None; pin = e["act"] == "C"; kind = 1 if pin or "BARE" in note else 2; worth = 5 if pin or key in ("ML", "MB") else 10; kind = 3 if key in ("ML", "MB") else kind; loads += e["act"] == "L"
        ev.append({"t": t, "type": "pickup", "target": key, "kind": kind, "act": "load" if e["act"] == "L" else "intake" if e["act"] in "IC" else "grab"}); carry.append((t, kind))
        steps.append(f"Loader: load {loads} ({'bare pin' if kind == 1 else 'stack'})" if e["act"] == "L" else "Drive forward, INTAKE a pin from the " + ("right" if key[1] == "B" else "left") + " cluster" if pin else ("Drive forward, INTAKE the " if e["act"] == "I" else "Back onto the ") + WHERE[key])
assert len(steps) == len(notes) and loads <= 7 and (MATCH or abs(F[-1][1]) + abs(F[-1][2]) < 23.8)
if MATCH: total = min(total, 15); ev = [e for e in ev if e["t"] <= total] # the field cuts it off
def mix(P, q):
    k = bisect.bisect_right([p[0] for p in P], q); lo, hi = P[max(0, k - 1)], P[min(k, len(P) - 1)]
    u = 0 if hi[0] <= lo[0] else (q - lo[0]) / (hi[0] - lo[0]); return [a + (b - a) * min(1, max(0, u)) for a, b in zip(lo[1:4], hi[1:4])], (hi if u > 0 else lo)
fr = {k: [] for k in ("x", "y", "h", "lift", "carry", "step")}; T = [f[0] for f in F]; EB = [e["b"] for e in E]
for f in range(int(total * FPS) + 2):
    q = min(f / FPS, total - 1e-6); (x, y, h), _ = mix(F[max(0, bisect.bisect_right(T, q) - 2):bisect.bisect_right(T, q) + 2], q); (z,), _ = mix(lift, q)
    for k, v in zip(fr, (round(x, 3), round(y, 3), round(h, 2), round(max(0, z), 2), [c for w, c in carry if w <= q][-1], min(len(E) - 1, bisect.bisect_right(EB, q)))): fr[k].append(v)
if not MATCH: ev.append({"t": total, "type": "park", "pts": 8})
pts = sum(e.get("pts", 0) for e in ev)
D.update(title=INFO[0], total=total, frames=fr, events=sorted(ev, key=lambda e: e["t"]), steps=steps)
if MATCH: # the partner of A1 and A2 only leaves the wall; for the others it works on its own side (not drawn)
    D.update(limit=15.0, phase="AUTONOMOUS", summary=INFO[1]); P = D.pop("partner")
    if RUN in ("A1", "A2"): y = P["y"]; n = len(fr["x"]); D["partner"] = {**P, "y": (y + [y[-1]] * n)[:n]}
json.dump(D, open(sys.argv[3], "w")); print(round(total, 2), "s,", pts, "points,", {GOAL[k]: v for k, v in on.items()}, "loads", loads)
