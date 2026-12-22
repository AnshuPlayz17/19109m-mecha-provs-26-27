"""AWP route for events that qualify to Worlds (auto A1). python3 awp_qualifier_route.py check"""
import bisect, math, sys
TILE = 23.8
T = TILE
LD = (-56.5, -59.2)
GOALS = {"TS": (-T, 2 * T), "LS": (-2 * T, T), "G2": (-2 * T, -T), "G3": (-T, -2 * T), "BR": (T, -2 * T), "TALL": (0, 0)}
# (x, y, heading, act, text, extra). act: None = drive through without stopping
REACH = 11.35  # robot center to the claw target (body 7.25 + goal radius 3.5 + 0.6)
def back(target, h, extra=0.0):  # robot center for backing onto `target` with heading h (back faces the target)
    tx, ty = target
    r = REACH + extra
    return (round(tx + r * math.sin(math.radians(h)), 1), round(ty + r * math.cos(math.radians(h)), 1))
STACKS = {"FS": (-T, -T), "CS": (-2 * T, -2 * T), "A": (-69.5, 24), "D": (24, -69.5), "B": (-24, -69.5), "C": (-69.5, -24), "FS2": (T, T), "CS2": (2 * T, 2 * T), "T": (-24, 69.5), "T2": (24, 69.5), "R2": (69.5, 24)}
# clusters: a cup in the middle, 4 bare pins around it (5" out)
CL = {"KL": (-T, T), "KB": (T, -T)}
MID = {"ML": (-T, 0), "MB": (0, -T), "MR": (T, 0), "MT": (0, T)}  # pins on the corners of the middle square
CPINS = {}
for kname, (kx, ky) in CL.items():
    for side, (ox, oy) in {"W": (-5, 0), "E": (5, 0), "S": (0, -5), "N": (0, 5)}.items():
        CPINS[kname + side] = (kx + ox, ky + oy)
for side, (ox, oy) in {"C": (0, 0), "W": (-5, 0), "E": (5, 0), "S": (0, -5), "N": (0, 5)}.items():
    CPINS["CC" + side] = (-2 * T + ox, 2 * T + oy)  # top-left corner cluster: 5 bare pins
PINS = {}
FRONT = 9.45  # robot center to where the intake takes a stack (body 7.25 + 2.2)

# (x, y, heading, act, text, goal or stack). act None = drive through without stopping
R = [
 (-63.5, -9.0, 270.0, 'start', 'Start square against the left toggle, preload in the claw', None),
 (-63.5, -9.0, 270.0, 'arm', 'Already at it, intake runs: LEFT TOGGLE flips red', None),
 (-57.4, -11.3, 320.3, 'stop', 'Back off the toggle, turning toward Goal 2', None),
 (-54.59, -14.86, 322.0, 'score', 'Back onto Red Goal 2: PRELOAD', 'G2'),
 (-57.1, -10.6, 347.1, 'stop', 'Roll off the goal', None),
 (-60.39, -17.23, 53.4, 'grab', 'Back onto the wall stack beside Goal 2', 'C'),
 (-57.69, -18.61, 297.2, 'score', 'Back onto Red Goal 2: wall stack', 'G2'),
 (-59.92, -17.47, 297.2, 'stop', 'Ease off the goal (2.5 in)', None),
 (-54.26, -38.41, 324.1, 'grab', 'Back onto the corner stack', 'CS'),
 (-52.23, -34.16, 204.1, 'score', 'Back onto Red Goal 2: corner stack', 'G2'),
 (-54.5, -37.3, 235.8, 'stop', 'Roll off the goal', None),
 (-30.64, -60.29, 324.2, 'grab', 'Back onto the wall stack under Goal 3', 'B'),
 (12.8, -50.38, 255.8, 'score', 'Back onto the BOTTOM-RIGHT SHORT GOAL: wall stack', 'BR'),
 (-0.8, -63.8, 180.0, 'arm', 'Off the goal toward the middle, square into the toggle, intake runs: BOTTOM TOGGLE flips red', None),
 (-18.63, -33.9, 152.9, 'grab', 'Back onto the middle stack', 'FS'),
 (-42.52, 13.65, 153.4, 'score', 'Back onto the LEFT SHORT GOAL: middle stack', 'LS'),
 (-40.7, 9.9, 153.3, 'stop', 'Back off the goal toward the middle', None),
]
# (turn in place first, how rounded the curve is)
MOVE = [(0, 0.5), (0, 0.5), (0, 0.36), (0, 0.43), (0, 0.32), (0, 0.4), (1, 0.21), (0, 0.5), (1, 0.19), (0, 0.12), (0, 0.37), (0, 0.3), (1, 0.33), (0, 0.29), (0, 0.18), (1, 0.61), (1, 0.12)]
ARM_STOP = 0.18  # s stopped at each toggle
# ---- planner: turn in place and/or curve; both use the same motor limits (outside wheel travel) ----
VF, AC, BK, SETTLE, HT = 74.0, 190.0, 190.0, 0.02, 5.5  # top speed in/s, accel and braking in/s^2, settle s, half track in
def wrap(a): return (a + 180) % 360 - 180
def hv(h): return (math.sin(math.radians(h)), math.cos(math.radians(h)))
def profile(L):
    """time for the outside wheels to travel L inches, and how far they are at time t"""
    k = AC / VF; lo, hi = 0.0, 5.0
    acc = lambda t: VF * (t - (1 - math.exp(-k * t)) / k)
    vel = lambda t: VF * (1 - math.exp(-k * t))
    for _ in range(50):
        m = (lo + hi) / 2
        if acc(m) + vel(m) ** 2 / (2 * BK) < L: lo = m
        else: hi = m
    v = vel(lo); te = lo + v / BK
    def s(t): return acc(t) if t <= lo else (L if t >= te else L - 0.5 * BK * (te - t) ** 2)
    return te + SETTLE, s
def act_time(i):
    a = R[i][3]
    # no waits: lift and lower on the way in, open and leave; close while rolling onto a stack.
    # each toggle needs 0.35 s of contact in total and the intake is already running on the way in
    return {"score": 0.20, "grab": 0.07, "intake": 0.4, "arm": ARM_STOP + (0.19 if R[i][0] < R[i][1] else 0)}.get(a, 0.0)
segs = []; PRIMS = []
def spin(x, y, h, to, k):
    d = wrap(to - h)
    if abs(d) <= 1: return
    T_, s = profile(HT * math.radians(abs(d))); L = HT * math.radians(abs(d))
    segs.append((T_, lambda u, x=x, y=y, h=h, d=d, T_=T_, s=s, L=L: (x, y, h + d * s(u * T_) / L), k, "turn"))
def drive(legs):
    pts = []; cum = [0.0]
    for k, poly in legs:
        for q in poly:
            if pts: cum.append(cum[-1] + math.hypot(q[0] - pts[-1][0], q[1] - pts[-1][1]) + HT * math.radians(abs(wrap(q[2] - pts[-1][2]))))
            pts.append(q)
    L = cum[-1]; T_, s = profile(L); t0 = 0.0; n = 0
    def at(t):
        d = min(L, max(0.0, s(t))); i = max(1, min(len(cum) - 1, bisect.bisect_left(cum, d)))
        f = 0 if cum[i] == cum[i - 1] else (d - cum[i - 1]) / (cum[i] - cum[i - 1]); a, b = pts[i - 1], pts[i]
        return (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + wrap(b[2] - a[2]) * f)
    for j, (k, poly) in enumerate(legs):
        n += len(poly); t1 = T_
        if j < len(legs) - 1:
            lo, hi = 0.0, T_
            for _ in range(40):
                m = (lo + hi) / 2
                if s(m) < cum[n - 1]: lo = m
                else: hi = m
            t1 = lo
        segs.append((max(1e-3, t1 - t0), lambda u, t0=t0, t1=t1: at(t0 + u * (t1 - t0)), k, "drive")); t0 = t1
x, y, h = R[0][:3]; legs = []; STEPS = []
segs.append((1e-3, lambda u, x=x, y=y, h=h: (x, y, h), 0, "act"))
def flush():
    global legs
    if legs: drive(legs); legs = []
for i in range(1, len(R)):
    nx, ny, nh, act, _, tgt = R[i]; pre, kk = MOVE[i]
    cx, cy = nx - x, ny - y; C = math.hypot(cx, cy)
    if C < 0.3:
        flush(); spin(x, y, h, nh, i); STEPS.append((i, True, False, True))
    else:
        e = hv(nh); sg = 1 if e[0] * cx + e[1] * cy >= 0 else -1
        if act in ("score", "grab"): sg = -1  # always back onto goals and stacks
        q = hv(h); off = math.degrees(math.acos(max(-1, min(1, sg * (q[0] * cx + q[1] * cy) / C))))
        turned = off > 100 or (pre and off > 1)
        if turned:
            flush(); w = math.degrees(math.atan2(cx, cy)) + (0 if sg > 0 else 180); w = h + wrap(w - h); spin(x, y, h, w, i); h = w; q = hv(h); off = 0
        end = math.degrees(math.acos(max(-1, min(1, sg * (e[0] * cx + e[1] * cy) / C))))
        STEPS.append((i, sg > 0, turned, off < 4 and end < 4))
        d = kk * C; p = [(x, y), (x + sg * q[0] * d, y + sg * q[1] * d), (nx - sg * e[0] * d, ny - sg * e[1] * d), (nx, ny)]; poly = []
        for m in range(121):
            u = m / 120; v = 1 - u; w = (v ** 3, 3 * v * v * u, 3 * v * u * u, u ** 3)
            tx, ty = (sum(c * (p[j + 1][z] - p[j][z]) for j, c in enumerate((v * v, 2 * v * u, u * u))) for z in (0, 1))
            poly.append((sum(w[j] * p[j][0] for j in range(4)), sum(w[j] * p[j][1] for j in range(4)), math.degrees(math.atan2(sg * tx, sg * ty))))
        legs.append((i, poly))
    x, y, h = nx, ny, nh
    if act is not None or i == len(R) - 1:
        flush()
        if act_time(i) > 0: segs.append((act_time(i), lambda u, x=x, y=y, h=h: (x, y, h), i, "act"))
# Turn into a long drive: the drive starts 0.06 s before the turn ends (the code does this in runFast)
ROLL, LONG = 0.06, 10.0
def _blend():
    out = []; carry = None  # carry: the last bit of the turn, still finishing while the drive starts
    for j, (d, fn, k, ph) in enumerate(segs):
        nxt = segs[j + 1] if j + 1 < len(segs) else None; cut = 0.0
        if ph == "turn" and nxt and nxt[3] == "drive":
            a, b = nxt[1](0), nxt[1](1)
            if math.hypot(b[0] - a[0], b[1] - a[1]) > LONG: cut = ROLL
        D = d - cut
        def f(u, d=d, D=D, fn=fn, c=carry):
            t = u * D; x, y, h = fn(t / d)
            if c and t < ROLL: x, y, h = x, y, h + wrap(c[0]((c[1] + t) / c[2])[2] - c[0](1)[2])
            return x, y, h
        out.append((D, f, k, ph)); carry = (fn, D, d) if cut else None
    segs[:] = out
_blend()
TOTAL = sum(s[0] for s in segs)
if len(sys.argv) > 1 and sys.argv[1] == "check": print("total", round(TOTAL, 2), "s")
# ---- crash check ----
HOLD = 3.0
