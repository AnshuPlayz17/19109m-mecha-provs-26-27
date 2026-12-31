# Rough plans for the rebuilt robot (Dec 31, before the final CAD)
Not routes: the robot does not run these. They show what fits. `rough.cpp` is a copy of `refine.cpp` with the new shape
(14 in body, 17.77 in at the front flaps) and with turn-and-reach: turn at the goal, the 4-bar moves out meanwhile.

    g++ -std=c++20 -O3 -march=native -ffast-math -pthread -DMID rough.cpp -o roughm   # match autos
    g++ -std=c++20 -O3 -march=native -ffast-math -pthread rough.cpp -o roughs         # skills
    export GRIP=45 FLEX=1 REACH=12.2 RMIN=9.4 TSTART=.4 SCORE=.2 GRAB=.1 TOG=.4 LOADT=.4 INTK=.3
    ZONE=3 ./roughm 12 big bigawp.order      # ZONE=5 for L autos
    ZONE=0 ./roughs 35 s178 178.order

A time over 99 means a drive has no path (99 s each). All settings are the `E("NAME", default)` lines.

| Order | Time | With |
|---|---|---|
| bigawp (7 halves, 3 goals) | 14.4 s | the quick stops above (15.7 with slow ones) |
| L4 (normal AWP, 6 halves) | 14.1 s | slow stops, reach 11.9, 4-bar moving while turning |
| 178 skills | 62.0 s | quick stops; fine-tuning usually takes off about 5% |
| 188 skills | 67.9 s | quick stops; 66.7 with a 73 in/s drive |

GUESSES: flap depth 4 in, top speed 62 in/s, acceleration 170 in/s2, every stop time, the wheel grip.
Claw center has to reach 11.7 to 12.3 in from the turning center (shorter: the back hits the goal; longer: over 24 in).
Next, with the CAD: put the real numbers in, search every skills order again (`search.cpp` with the new shape).
