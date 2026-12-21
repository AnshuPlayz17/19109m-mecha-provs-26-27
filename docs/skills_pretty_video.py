"""Polished skills-run video: anti-aliased field, smooth 60 fps, animated score.
Usage: python3 skills_pretty_video.py <route_script.py> <out.mp4> "<title>"
Reuses the route, motion and timing from the route script, so it matches the plan exactly."""
import math, subprocess, sys
import cairo

ROUTE, OUT, TITLE = sys.argv[1], sys.argv[2], sys.argv[3]
src = open(ROUTE).read()
src = src[:src.index('# ---- static field layer')] if '# ---- static field layer' in src else src[:src.index('HOLD = 3.0')]
sys.argv = ['x', 'none']
G = {}
exec(compile(src, 'route', 'exec'), G)
R, segs, TOTAL = G['R'], G['segs'], G['TOTAL']
STACKS, CPINS, MID, CL, GOALS, T, LD = G['STACKS'], G['CPINS'], G['MID'], G['CL'], G['GOALS'], G['T'], G['LD']
WALL = 3 * 23.8
W, H, FPS = 1920, 1080, 60
INTRO, OUTRO = 1.2, 4.0

# ---------- timeline ----------
seg_t = []; acc = 0
for dur, fn, i, ph in segs:
    seg_t.append((acc, dur, fn, i, ph)); acc += dur
def pose_at(t):
    t = min(max(t, 0), TOTAL)
    for a, dur, fn, i, ph in seg_t:
        if t <= a + dur:
            u = 0 if dur == 0 else (t - a) / dur
            return fn(min(1, max(0, u))), i, ph
    a, dur, fn, i, ph = seg_t[-1]; return fn(1), i, ph
# when each step's action finishes
step_done = {}
for a, dur, fn, i, ph in seg_t:
    if ph == "act": step_done[i] = a + dur
    else: step_done.setdefault(i, None)
for i in range(len(R)):
    if step_done.get(i) is None:
        step_done[i] = max([a + d for a, d, f, j, p in seg_t if j == i], default=0)
step_start = {}
for a, dur, fn, i, ph in seg_t: step_start.setdefault(i, a)
NAMES = {"G2": "Red Goal 2", "G3": "Red Goal 3", "LS": "Left short goal", "TS": "Top short goal", "BR": "Bottom-right short goal", "TALL": "Tall goal"}
events = []  # (time, points, label, goal)
for i, r in enumerate(R):
    if r[3] in ("score", "tall"): events.append((step_done[i], 5 if "red side up" in r[4] else 10, NAMES.get(r[5], r[5]), r[5]))
events.append((TOTAL, 8, "Park in the middle", "TALL"))
events.sort()
pickups = {R[i][5]: step_done[i] for i in range(len(R)) if R[i][3] in ("grab", "intake", "pick")}
loads = [step_done[i] for i in range(len(R)) if R[i][3] == "load"]
# toggles: the start one flips at once; others when the robot passes the node that says so
toggles = {"L": 0.0}
for i, r in enumerate(R):
    txt = r[4].lower()
    if "toggle flips" in txt and i > 0:
        when = step_start.get(i + 1, step_done[i]) if r[3] is None else step_done[i]
        if "top" in txt: toggles["T"] = when
        elif "bottom" in txt: toggles["B"] = when
# carried piece
carry = []; c = False
for r in R:
    if r[3] in ("grab", "load", "intake", "pick"): c = True
    if r[3] in ("score", "tall"): c = False
    carry.append(c)

# ---------- drawing helpers ----------
FS = 7.0  # px per inch (field about 1000 px)
FX, FY = 60 + WALL * FS, 540
def P(x, y): return (FX + x * FS, FY - y * FS)
BG = (0.055, 0.063, 0.082); FLOOR = (0.105, 0.118, 0.145)
RED = (0.93, 0.27, 0.29); BLUE = (0.26, 0.52, 0.96); YEL = (0.98, 0.78, 0.18); GREY = (0.55, 0.58, 0.64); WHITE = (0.94, 0.95, 0.97)
def ease(u): u = min(1, max(0, u)); return u * u * (3 - 2 * u)
def ease_out(u): u = min(1, max(0, u)); return 1 - (1 - u) ** 3
def rrect(cr, x, y, w, h, r):
    cr.new_path(); cr.arc(x + w - r, y + r, r, -math.pi / 2, 0); cr.arc(x + w - r, y + h - r, r, 0, math.pi / 2)
    cr.arc(x + r, y + h - r, r, math.pi / 2, math.pi); cr.arc(x + r, y + r, r, math.pi, 1.5 * math.pi); cr.close_path()
def circle(cr, x, y, r, fill, stroke=None, lw=2, alpha=1):
    X, Y = P(x, y); cr.new_path(); cr.arc(X, Y, r, 0, 2 * math.pi)
    cr.set_source_rgba(*fill, alpha)
    if stroke: cr.fill_preserve(); cr.set_source_rgba(*stroke, alpha); cr.set_line_width(lw); cr.stroke()
    else: cr.fill()
def text(cr, s, x, y, size, color=WHITE, weight="Bold", align="left", alpha=1, spacing=0):
    cr.select_font_face("Inter", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD if weight == "Bold" else cairo.FONT_WEIGHT_NORMAL)
    cr.set_font_size(size); ext = cr.text_extents(s)
    dx = {"left": 0, "center": -ext.width / 2 - ext.x_bearing, "right": -ext.width - ext.x_bearing}[align]
    cr.new_path(); cr.move_to(x + dx, y); cr.set_source_rgba(*color, alpha); cr.show_text(s); cr.new_path()
    return ext.width

def draw_field(cr, t):
    x0, y0 = P(-WALL, WALL); x1, y1 = P(WALL, -WALL)
    # shadow + floor
    rrect(cr, x0 - 14, y0 - 14, x1 - x0 + 28, y1 - y0 + 28, 18); cr.set_source_rgb(0.08, 0.09, 0.115); cr.fill()
    cr.rectangle(x0, y0, x1 - x0, y1 - y0); cr.set_source_rgb(*FLOOR); cr.fill()
    # owned quadrants (triangles from each wall to the center) fade in when their toggle flips
    tri = {"L": [(-WALL, WALL), (0, 0), (-WALL, -WALL)], "T": [(-WALL, WALL), (0, 0), (WALL, WALL)], "B": [(-WALL, -WALL), (0, 0), (WALL, -WALL)]}
    col = {"L": RED, "B": RED, "T": BLUE}
    for k, when in toggles.items():
        a = ease((t - when) / 0.6) * 0.16
        if a > 0:
            cr.move_to(*P(*tri[k][0]))
            for p in tri[k][1:]: cr.line_to(*P(*p))
            cr.close_path(); cr.set_source_rgba(*col[k], a); cr.fill()
    # tile grid
    cr.set_line_width(1); cr.set_source_rgba(1, 1, 1, 0.05)
    for k in range(1, 6):
        a = -WALL + k * 23.8
        cr.move_to(*P(a, WALL)); cr.line_to(*P(a, -WALL)); cr.move_to(*P(-WALL, a)); cr.line_to(*P(WALL, a)); cr.stroke()
    # field lines: double line on one diagonal, single on the other, middle square
    cr.set_source_rgba(1, 1, 1, 0.55); cr.set_line_width(2)
    for off in (-0.6, 0.6):
        cr.move_to(*P(-WALL + off, WALL + off)); cr.line_to(*P(WALL + off, -WALL + off)); cr.stroke()
    cr.move_to(*P(-WALL, -WALL)); cr.line_to(*P(-23.8 / 2, -23.8 / 2)); cr.move_to(*P(23.8 / 2, 23.8 / 2)); cr.line_to(*P(WALL, WALL)); cr.stroke()
    cr.move_to(*P(-23.8, 0)); cr.line_to(*P(0, 23.8)); cr.line_to(*P(23.8, 0)); cr.line_to(*P(0, -23.8)); cr.close_path(); cr.stroke()
    # walls
    rrect(cr, x0, y0, x1 - x0, y1 - y0, 4); cr.set_source_rgb(0.32, 0.35, 0.41); cr.set_line_width(6); cr.stroke()
    # loader
    lx0, ly0 = P(-WALL, -55); lx1, ly1 = P(-WALL + 4.5, -64.5)
    rrect(cr, lx0, ly0, lx1 - lx0, ly1 - ly0, 3); cr.set_source_rgb(*RED); cr.fill()
    pulse = max([math.exp(-((t - lt) / 0.25) ** 2) for lt in loads] + [0])
    if pulse > 0.02:
        rrect(cr, lx0 - 4, ly0 - 4, lx1 - lx0 + 8, ly1 - ly0 + 8, 5); cr.set_source_rgba(*YEL, 0.6 * pulse); cr.set_line_width(3); cr.stroke()
    text(cr, "LOADER", lx0 + 2, ly0 - 10, 13, GREY, alpha=0.8)
    # toggles
    for k, (tx, ty, vert) in {"L": (-WALL, 0, True), "R": (WALL, 0, True), "T": (0, WALL, False), "B": (0, -WALL, False)}.items():
        X, Y = P(tx, ty)
        c0 = YEL
        if k in toggles:
            u = ease((t - toggles[k]) / 0.4)
            c1 = BLUE if k == "T" else RED
            c0 = tuple(c0[j] + (c1[j] - c0[j]) * u for j in range(3))
        if vert: rrect(cr, X - 5, Y - 30, 10, 60, 4)
        else: rrect(cr, X - 30, Y - 5, 60, 10, 4)
        cr.set_source_rgb(*c0); cr.fill()

def stack_icon(cr, x, y, alpha=1):
    circle(cr, x, y, 15, (0.78, 0.80, 0.84), (0.12, 0.13, 0.16), 2, alpha)  # cup
    circle(cr, x, y, 8, YEL, (0.12, 0.13, 0.16), 1.5, alpha)  # pin on top
def pin_icon(cr, x, y, alpha=1, r=8):
    circle(cr, x, y, r, YEL, (0.12, 0.13, 0.16), 1.5, alpha)

def draw_pieces(cr, t, counts, pops):
    def gone_alpha(key):
        if key not in pickups: return 1
        return 1 - ease((t - pickups[key] + 0.1) / 0.25)
    for key, (px, py) in STACKS.items():
        a = gone_alpha(key)
        if a > 0: stack_icon(cr, px, py, a)
    for (px, py) in [(69.5, 24), (69.5, -24), (24, 69.5)]:
        if (px, py) not in STACKS.values(): stack_icon(cr, px, py)
    for key, (px, py) in CPINS.items():
        a = gone_alpha(key)
        if a > 0: pin_icon(cr, px, py, a, 7)
    for ox, oy in [(0, 0), (5, 0), (-5, 0), (0, 5), (0, -5)]: pin_icon(cr, 2 * T + ox, -2 * T + oy, 1, 7)
    for kx, ky in CL.values(): circle(cr, kx, ky, 11, (0.78, 0.80, 0.84), (0.12, 0.13, 0.16), 2)
    for key, (px, py) in MID.items():
        X, Y = P(px, py)
        cr.new_path(); cr.arc(X, Y, 9, math.pi, 2 * math.pi); cr.close_path(); cr.set_source_rgb(*RED); cr.fill()
        cr.new_path(); cr.arc(X, Y, 9, 0, math.pi); cr.close_path(); cr.set_source_rgb(*BLUE); cr.fill()
    # goals
    goal_style = {"G2": RED, "G3": RED, "LS": GREY, "TS": GREY, "BR": GREY, "TALL": (0.40, 0.43, 0.50)}
    allg = dict(GOALS); allg.update({"BL1": (2 * T, T), "BL2": (T, 2 * T), "RS": (2 * T, -T)})
    for g, (gx, gy) in allg.items():
        col = goal_style.get(g, BLUE if g.startswith("BL") else GREY)
        r = 30 if g == "TALL" else 22
        circle(cr, gx, gy, r, FLOOR, col, 4)
        n = counts.get(g, 0)
        if n:
            s = 1 + 0.35 * pops.get(g, 0)
            X, Y = P(gx, gy)
            cr.new_path(); cr.arc(X, Y, (r - 6) * s, 0, 2 * math.pi); cr.set_source_rgb(*YEL); cr.fill()
            text(cr, str(n), X, Y + 7 * s, 20 * s, (0.08, 0.09, 0.11), align="center")
    for g, lab in {"G2": "GOAL 2", "G3": "GOAL 3", "TALL": "TALL"}.items():
        X, Y = P(*GOALS[g]); text(cr, lab, X, Y + (48 if g == "TALL" else 40), 12, GREY, align="center", alpha=0.85)

def draw_trail(cr, pts):
    n = len(pts)
    if n < 2: return
    cr.set_line_cap(cairo.LINE_CAP_ROUND); cr.set_line_join(cairo.LINE_JOIN_ROUND)
    step = 3
    for k in range(0, n - step, step):
        age = (n - k) / n
        cr.new_path(); cr.set_source_rgba(*RED, 0.18 + 0.7 * (1 - age) ** 2)
        cr.set_line_width(3.5)
        cr.move_to(*P(*pts[k])); cr.line_to(*P(*pts[min(k + step, n - 1)])); cr.stroke()

def draw_robot(cr, x, y, h, carrying):
    X, Y = P(x, y)
    cr.save(); cr.translate(X, Y); cr.rotate(math.radians(h))
    w, l = 13 * FS, 14.5 * FS
    rrect(cr, -w / 2 + 4, -l / 2 + 8, w, l, 10); cr.set_source_rgba(0, 0, 0, 0.35); cr.fill()  # shadow
    rrect(cr, -w / 2, -l / 2, w, l, 10); cr.set_source_rgb(0.17, 0.19, 0.23); cr.fill_preserve()
    cr.set_source_rgb(0.45, 0.49, 0.56); cr.set_line_width(2.5); cr.stroke()
    for sx in (-1, 1):  # wheels
        rrect(cr, sx * (w / 2) - 7, -l / 2 + 10, 14, 34, 4); cr.set_source_rgb(0.08, 0.09, 0.11); cr.fill()
        rrect(cr, sx * (w / 2) - 7, l / 2 - 44, 14, 34, 4); cr.fill()
    cr.move_to(0, -l / 2 + 18); cr.line_to(-18, -l / 2 + 44); cr.line_to(18, -l / 2 + 44); cr.close_path()  # front arrow
    cr.set_source_rgb(*WHITE); cr.fill()
    rrect(cr, -w / 2 + 14, l / 2 - 14, w - 28, 10, 4); cr.set_source_rgb(*RED); cr.fill()  # claw at the back
    if carrying:
        cr.new_path(); cr.arc(0, l / 2 - 34, 13, 0, 2 * math.pi); cr.set_source_rgb(0.78, 0.80, 0.84); cr.fill()
        cr.arc(0, l / 2 - 34, 7, 0, 2 * math.pi); cr.set_source_rgb(*YEL); cr.fill()
    cr.restore()

def draw_panel(cr, t, tt, score_disp, pop, halves, step_txt, step_fade, log):
    px = 1130
    text(cr, "19109M", px, 92, 22, (0.62, 0.66, 0.73))
    text(cr, "  ·  " + TITLE, px + 88, 92, 22, (0.62, 0.66, 0.73), weight="Normal")
    text(cr, "ROBOT SKILLS", px, 128, 15, RED)
    # score card
    rrect(cr, px, 160, 720, 250, 22); cr.set_source_rgb(0.09, 0.10, 0.13); cr.fill_preserve(); cr.set_source_rgba(1, 1, 1, 0.06); cr.set_line_width(1.5); cr.stroke()
    text(cr, "SCORE", px + 36, 212, 16, (0.55, 0.59, 0.66))
    s = 1 + 0.12 * pop
    cr.save(); cr.translate(px + 36, 352); cr.scale(s, s)
    text(cr, f"{int(round(score_disp))}", 0, 0, 132, WHITE); cr.restore()
    text(cr, f"{halves} halves", px + 690, 352, 26, (0.62, 0.66, 0.73), align="right", weight="Normal")
    text(cr, "+ park" if tt >= TOTAL else "", px + 690, 316, 22, YEL, align="right")
    # timer
    left = max(0.0, 60 - tt)
    text(cr, "TIME", px, 470, 16, (0.55, 0.59, 0.66))
    text(cr, f"{int(left // 60)}:{int(left % 60):02d}", px + 720, 474, 30, WHITE, align="right")
    rrect(cr, px, 492, 720, 10, 5); cr.set_source_rgba(1, 1, 1, 0.08); cr.fill()
    frac = min(1, tt / 60)
    if frac > 0:
        rrect(cr, px, 492, max(10, 720 * frac), 10, 5); cr.set_source_rgb(*(RED if left > 10 else YEL)); cr.fill()
    # current step
    text(cr, "NOW", px, 562, 16, (0.55, 0.59, 0.66))
    words = step_txt.split(); lines = [""]
    cr.select_font_face("Inter", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_NORMAL); cr.set_font_size(26)
    for w_ in words:
        trial = (lines[-1] + " " + w_).strip()
        if cr.text_extents(trial).width > 700: lines.append(w_)
        else: lines[-1] = trial
    for k, ln in enumerate(lines[:3]):
        text(cr, ln, px, 600 + 36 * k + 10 * (1 - step_fade), 26, WHITE, weight="Normal", alpha=step_fade)
    # score log
    text(cr, "SCORED", px, 760, 16, (0.55, 0.59, 0.66))
    for k, (et, pts, lab) in enumerate(log[:5]):
        a = ease((tt - et) / 0.35) * (1 - 0.16 * k)
        y = 800 + 46 * k - 14 * (1 - ease((tt - et) / 0.35)) * (k == 0)
        rrect(cr, px, y - 30, 720, 40, 10); cr.set_source_rgba(1, 1, 1, 0.04 * a / max(a, 1e-6) if a > 0 else 0); cr.fill()
        text(cr, f"+{pts}", px + 18, y - 3, 22, YEL, alpha=a)
        text(cr, lab, px + 90, y - 3, 22, WHITE, weight="Normal", alpha=a)
        text(cr, f"{int(et // 60)}:{int(et % 60):02d}", px + 700, y - 3, 18, (0.55, 0.59, 0.66), align="right", alpha=a)

# ---------- render ----------
surface = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
cr = cairo.Context(surface)
cr.set_antialias(cairo.ANTIALIAS_BEST)
fo = cairo.FontOptions(); fo.set_antialias(cairo.ANTIALIAS_GRAY); cr.set_font_options(fo)
p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgra", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
                      "-c:v", "libx264", "-preset", "slow", "-crf", "16", "-pix_fmt", "yuv420p", "-movflags", "+faststart", OUT], stdin=subprocess.PIPE)
trail = []
nframes = int((INTRO + TOTAL + OUTRO) * FPS)
last_step = None; step_change = -10
final = sum(e[1] for e in events)
import os
PREVIEW = [float(v) for v in os.environ.get("PREVIEW", "").split(",") if v]
frames = [int((v + INTRO) * FPS) for v in PREVIEW] if PREVIEW else range(nframes)
if PREVIEW:
    p.stdin.close(); p.wait()
for f in frames:
    t = f / FPS; tt = t - INTRO  # run time
    if PREVIEW:  # rebuild the trail up to this time
        trail = [pose_at(k / FPS)[0][:2] for k in range(0, max(0, int(tt * FPS)))]
    (x, y, h), idx, ph = pose_at(tt)
    if tt >= 0 and tt <= TOTAL: trail.append((x, y))
    done = [e for e in events if e[0] <= tt]
    target = sum(e[1] for e in done)
    # smooth score: each event counts up over 0.35 s
    disp = sum(e[1] * ease_out((tt - e[0]) / 0.35) for e in done)
    pop = max([math.exp(-((tt - e[0]) / 0.18)) for e in done] + [0]) if done else 0
    counts = {}; pops = {}
    for e in done:
        if e[2] != "Park in the middle":
            counts[e[3]] = counts.get(e[3], 0) + 1
            pops[e[3]] = max(pops.get(e[3], 0), math.exp(-((tt - e[0]) / 0.15)))
    halves = sum(1 for e in done if e[1] in (5, 10))
    yellow = sum(1 for e in done if e[1] == 10); reds = sum(1 for e in done if e[1] == 5)
    carrying = carry[idx] if (ph == "act" and R[idx][3] in ("grab", "load", "intake", "pick")) else (carry[idx - 1] if idx > 0 else False)
    if tt >= TOTAL: carrying = False
    step_txt = "Get ready" if tt < 0 else ("Done: parked" if tt >= TOTAL else R[idx][4])
    if step_txt != last_step: last_step = step_txt; step_change = tt
    step_fade = ease((tt - step_change) / 0.25)
    cr.set_source_rgb(*BG); cr.paint()
    draw_field(cr, max(tt, 0))
    draw_trail(cr, trail)
    draw_pieces(cr, tt, counts, pops)
    draw_robot(cr, x, y, h, carrying)
    # floating +10 popups
    for e in done:
        u = (tt - e[0]) / 0.9
        if u < 1:
            gx, gy = GOALS.get(e[3], (0, 0)); X, Y = P(gx, gy)
            text(cr, f"+{e[1]}", X, Y - 40 - 46 * ease_out(u), 30, YEL, align="center", alpha=1 - u ** 2)
    log = [(e[0], e[1], e[2]) for e in reversed(done)]
    draw_panel(cr, t, max(tt, 0), disp, pop, halves, step_txt, step_fade, log)
    # outro card
    if tt > TOTAL + 0.8:
        a = ease((tt - TOTAL - 0.8) / 0.6)
        cr.set_source_rgba(*BG, 0.82 * a); cr.paint()
        text(cr, "FINAL SCORE", W / 2, 400, 28, (0.62, 0.66, 0.73), align="center", alpha=a)
        cr.save(); cr.translate(W / 2, 600); s = 0.9 + 0.1 * a; cr.scale(s, s)
        text(cr, str(final), 0, 0, 220, WHITE, align="center", alpha=a); cr.restore()
        extra = f" + {reds} red × 5" if reds else ""
        text(cr, f"{yellow} yellow × 10{extra} + 8 park  ·  {TOTAL:.1f} s", W / 2, 690, 30, YEL, align="center", alpha=a)
    if tt < 0:
        a = 1 - ease((t - 0.6) / 0.6)
        cr.set_source_rgba(*BG, 0.7 * a); cr.paint()
        text(cr, TITLE, W / 2, 560, 64, WHITE, align="center", alpha=a)
    surface.flush()
    if PREVIEW: surface.write_to_png(OUT.replace(".mp4", f"_p{tt:.1f}.png")); continue
    p.stdin.write(bytes(surface.get_data()))
if not PREVIEW: p.stdin.close(); p.wait()
surface.write_to_png(OUT.replace(".mp4", "_end.png"))
print("done", OUT, round(TOTAL, 1), "s", final, "pts")
