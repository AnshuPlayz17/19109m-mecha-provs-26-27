#!/usr/bin/env python3
"""Autos from one line of words. It plans the path, tunes it on simulated robots, tests it and puts it in the picker.

  python3 tools/auto.py new L7 "Name for the picker" "preload goal2, redblue middle, center goal2, corner goal2"
  python3 tools/auto.py tune L3         make it faster and safer (or: tune all, after filling in include/measured.hpp)
  python3 tools/auto.py test L3         200 slightly different robots (or: test all)
  python3 tools/auto.py list

Names: L.. = our left side (the bottom one, B.., is made too), A.. = the whole half while the partner only leaves the wall.
Stacks: wall1 (beside Goal 2), wall2 (by the left short goal), wall3 (under Goal 3), wall4 (bottom right), center, corner (yellow),
        redblue (left corner of the middle tape: only for "middle", and only one: a second one hides our red half)
Goals:  goal2, goal3, middle, left, right (the short goals)       Also: toggle (the bottom one, after a score)
How long to tune, in seconds: --time 60"""
import os, pathlib, random, re, shutil, subprocess, sys, tempfile
ROOT = pathlib.Path(__file__).resolve().parent.parent; PLANNER = ROOT / "docs" / "planner"; ROUTES = ROOT / "include" / "routes"
STACKS = {"wall1": "C", "wall2": "A", "wall3": "B", "wall4": "D", "center": "FS", "corner": "CS", "redblue": "ML"}
GOALS = {"goal2": "G2", "goal3": "G3", "middle": "TALL", "left": "LS", "right": "BR"}
CXX = os.environ.get("CXX", "c++"); CORES = max(1, min(4, (os.cpu_count() or 2) - 1))


def stop(why): sys.exit(f"\nStopped: {why}")


def run(*cmd, **more):
    done = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, **more)
    if done.returncode: stop((done.stderr or done.stdout)[-1500:])
    return done


def compile_(source, out, *flags): run(CXX, "-std=c++20", "-O3", "-w", "-pthread", "-I", PLANNER / "mac", *flags, source, "-o", out)


def names():
    return [l.split("|")[0].strip() for l in (PLANNER / "runs.txt").read_text().splitlines() if l.strip() and l[0] != "#"]


def make_code(name):
    print(run(sys.executable, PLANNER / "make_code.py", name).stdout.strip())
    if name[0] == "L": print(run(sys.executable, PLANNER / "make_code.py", "B" + name[1:]).stdout.strip())


def words(text):
    """[(stack or None, goal) or 'toggle', ...]"""
    todo = [q.split() for q in text.lower().split(",") if q.strip()]
    if not todo or todo[0][0] != "preload": stop('the first step has to be "preload <goal>"')
    steps = []
    used = set()
    for q in todo:
        if q == ["toggle"]:
            if not steps or steps[-1] == "toggle": stop("a toggle comes after a score")
            steps.append("toggle"); continue
        if len(q) != 2 or q[1] not in GOALS or (q[0] not in STACKS and q[0] != "preload"): stop(f'I don\'t know "{" ".join(q)}". Write a stack and a goal, like "corner goal2"')
        if q[0] in used: stop(f"{q[0]} is used twice")
        if (q[1] == "middle") != (q[0] == "redblue"): stop("only the redblue stack goes on the middle, never yellow")
        used.add(q[0]); steps.append((STACKS.get(q[0]), GOALS[q[1]]))
    return steps


def order(steps, dice):
    """One way to do it: always with the claw (the team's rule: the intake only for toggles), and from which side (refine.cpp improves the angles itself)."""
    out = ["15"]
    for s in steps:
        if s == "toggle": out.append(f"T {dice.randrange(5)}"); continue
        stack, goal = s
        if stack: out.append(f"P {stack} 0 {dice.randrange(0, 360, 5)}")
        out.append(f"G {goal} {225 if goal == 'TALL' else 315 if not stack and goal == 'G2' else dice.randrange(0, 360, 5)}")
    return "\n".join(out) + "\n"


def new(name, label, text):
    if not re.fullmatch(r"[AL][0-9]{1,2}", name): stop("call it L or A and a number, like L7")
    if name in names(): stop(f"{name} exists already. Take another number, or: tune {name}")
    if "|" in label or '"' in label or not 1 <= len(label) <= 18: stop("the picker name can have 1 to 18 letters")
    steps = words(text); dice = random.Random(1); env = {**os.environ, "ZONE": "3" if name[0] == "A" else "5", "INTK": ".2", "GRIP": "45"}
    with tempfile.TemporaryDirectory() as d:
        d = pathlib.Path(d); print("Looking for a path...", flush=True); compile_(PLANNER / "refine.cpp", d / "refine", "-DMID")
        best, since = (1e9, ""), 0
        def plan(o, secs):
            (d / "o").write_text(o); out = run(d / "refine", secs, "try", d / "o", cwd=d, env=env).stdout
            return float(re.search(r":\s*([\d.]+)", out)[1])
        for k in range(60): # first any way that works, then small changes to the best one
            o = order(steps, dice)
            if k >= 12 and best[1]:
                a, b = best[1].splitlines(), o.splitlines(); o = "\n".join(y if dice.random() < .3 else x for x, y in zip(a, b)) + "\n"
            t = plan(o, 0); since += 1
            if t < best[0] - .02: best, since = (t, o), 0
            if k % 10 == 9: print(f"  {k + 1} of 60, best {best[0]:.1f} s" + (" (not possible yet)" if best[0] > 90 else "") + "", flush=True)
            if best[0] < 90 and since > 20: break
        for _ in range(2): last = plan(best[1], 8)
        print(f"  rough plan: {last:.1f} s")
        if last > 90: stop("no way through for this order. Try another order, or other goals")
        shutil.copy(d / "try.plan", PLANNER / f"{name}.plan"); (PLANNER / f"{name}.order").write_text(best[1])
    with open(PLANNER / "runs.txt", "a") as f: f.write(f"{name} | {label} | {text}\n")
    make_code(name); tune(name); return test(name)


def tune(name):
    if name not in names() or not (PLANNER / f"{name}.plan").exists(): stop(f"there is no plan for {name}" + (" (B autos are made from the L ones)" if name[0] == "B" else ""))
    print(f"Tuning {name} for {SECONDS} s...", flush=True)
    with tempfile.TemporaryDirectory() as d:
        tool = pathlib.Path(d) / "smooth"; compile_(PLANNER / "smooth.cpp", tool, f"-DRUN={name}"); done = run(tool, SECONDS, CORES)
        (PLANNER / f"{name}.legs").write_text(done.stdout); print("  " + done.stderr.strip())
    make_code(name)


def test(name):
    ok = True
    with tempfile.TemporaryDirectory() as d:
        for n in [name] + ["B" + name[1:]] * (name[0] == "L"):
            tool = pathlib.Path(d) / n; compile_(ROOT / "tests" / "skills_sim.cpp", tool, f"-DRUN={n}"); out = subprocess.run([tool], capture_output=True, text=True)
            lines = [l for l in out.stdout.splitlines() if "random robots" in l or "extra" in l or l.startswith("FAIL")]; print("\n".join(l[:170] for l in lines)); ok &= out.returncode == 0
    print("Good: it can go on the robot." if ok else "NOT good enough yet: tune it longer, or try another order."); return ok


a = sys.argv[1:]; SECONDS = 60
if "--time" in a: k = a.index("--time"); SECONDS = int(a[k + 1]); del a[k:k + 2]
if len(a) == 4 and a[0] == "new": sys.exit(not new(a[1].upper(), a[2], a[3]))
elif len(a) == 2 and a[0] == "tune":
    todo = names() if a[1] == "all" else [a[1].upper()]
    for n in todo: tune(n)
    sys.exit(not all([test(n) for n in todo]))
elif len(a) == 2 and a[0] == "test": sys.exit(not all([test(n) for n in (names() if a[1] == "all" else [a[1].upper()])]))
elif a == ["list"]: print((PLANNER / "runs.txt").read_text())
else: print(__doc__)
