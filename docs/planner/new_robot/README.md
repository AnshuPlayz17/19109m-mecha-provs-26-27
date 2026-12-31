# Rough plans for the rebuilt robot (Dec 31, before the final CAD)
Not routes: the robot does not run these. They show what fits. `rough.cpp` is a copy of `refine.cpp` with the new shape
(14 in body, 17.77 in at the front flaps) and with turn-and-reach: turn at the goal, the 4-bar moves out meanwhile.

    g++ -std=c++20 -O3 -march=native -ffast-math -pthread -DMID rough.cpp -o roughm   # match autos
    g++ -std=c++20 -O3 -march=native -ffast-math -pthread rough.cpp -o roughs         # skills
    export GRIP=45 TH=2 TSTART=.4 SCORE=.2 GRAB=.1 TOG=.4 LOADT=.4 INTK=.3   # quick stops; leave the times out for the slow ones
    ZONE=3 ./roughm 13 big bigawp.order      # ZONE=5 for L autos
    ZONE=0 ./roughs 44 s178 178.order

Reaches (turning center to claw center): `STACKR` 9.3 (stack on the field), `GOALR` 8.0 (goals, inside the aligner), `WALLR` 11.9
(wall stacks: a guess, the CAD doesn't say), `LOADR` 9.3 (loader: a guess).

A time over 99 means a drive has no path (99 s each). All settings are the `E("NAME", default)` lines.

v28k numbers (goal 7.97, field 8.4, wall 10.7): Big AWP 15.6 s again. L4 14.5 s, but only with OVER=9 (9 in over the line); at 7.5 one drive has no path. 10.4 in or less at the wall: no path.

The path of the team's video (`ZONE=3`): `video6.order` 13.3 s (6 halves, 3 goals), `video7.order` 15.6 s (+ red-blue on the middle; slow stops 16.8 s).

The team wants `video7.order` (15.5 s with `TH=4`, 48 s of searching, that is `video7.plan`). One that ends near the loader, only 6 halves: `video_loader.order` 13.75 s (TH=2, 30 s of searching), slow stops 15.65 s. Driving to the loader after `video6.order` instead: 16.9 s, it has to go round the goal.

WAIT for the new claw (Dec 31): the 4-bar stops at 19 and 130 deg only, reach 8.8 to 9.4 in at the low stop; no path to any wall stack with that.

Before that (4-bar at 30 deg): `FARR=10.5 SECOND=1 STACKR=10.5 WALLR=10.8`

| Order | Time |
|---|---|
| L3 (3 halves), slow stops | 8.3 s |
| L4 (normal AWP, 6 halves), quick / slow stops | 14.4 s / 15.5 s |
| L4, quick stops, 18 deg everywhere but at the wall (`FARR=9.3 STACKR=9.3`) | 14.8 s |
| bigawp (7 halves, 3 goals), quick stops | 15.6 s |
| 178 skills, quick stops | about 67 s (one drive not found yet) |

Older, claw at 50 deg (11.9 in, too long with a turner corner forward): L4 14.1 s, bigawp 15.5 s. Every goal at 8.0 in: 14.8 s, 16.5 s.

- WALL STACKS NEED 10.7 IN OR MORE of reach. At 8.0 in and less there is no path: wall stack and goal are 22 in apart and the robot
  (10.08 in to the front) doesn't fit between them. 9.3 in didn't work either.
- The aligner costs about 1.7 s per auto: straight in and straight out at every goal.

GUESSES: top speed 62 in/s, acceleration 170 in/s2, every stop time, the wheel grip, wall stack and loader reach, short and tall goals
like the alliance goal, the aligner lets a goal in when it is less than 1 in off center.
Next, with the CAD: put the real numbers in, search every skills order again (`search.cpp` with the new shape).
