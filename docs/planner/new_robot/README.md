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

| Order | every goal at 8.0 in | each piece with the reach the CAD allows (`FARR`) | alliance 2nd piece at 48 deg too (`SECOND=1`) |
|---|---|---|---|
| L3 (3 halves), slow stops | 8.6 s | 8.5 s | |
| L4 (normal AWP, 6 halves), slow stops | 15.9 s | 15.1 s | |
| L4, quick stops | 14.8 s | 14.1 s | 13.8 s |
| bigawp (7 halves, 3 goals), quick stops | 16.5 s | 15.5 s | 15.3 s |
| 178 skills, quick stops | about 70 s | 67.4 s | |
| 188 skills, quick stops | 75.5 s | one drive not found yet | |

Run with `WALLR=11.7`. `FARR=0` = every goal at `GOALR`.

- WALL STACKS NEED 10.7 IN OR MORE of reach. At 8.0 in and less there is no path: wall stack and goal are 22 in apart and the robot
  (10.08 in to the front) doesn't fit between them. 9.3 in didn't work either.
- The aligner costs about 1.7 s per auto: straight in and straight out at every goal.

GUESSES: top speed 62 in/s, acceleration 170 in/s2, every stop time, the wheel grip, wall stack and loader reach, short and tall goals
like the alliance goal, the aligner lets a goal in when it is less than 1 in off center.
Next, with the CAD: put the real numbers in, search every skills order again (`search.cpp` with the new shape).
