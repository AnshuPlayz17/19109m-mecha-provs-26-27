# 19109M rebuild (Override 2026-27)

PROS 4.2.2, LemLib 0.5.6, liblvgl 9.2. Code for the REBUILT robot (target early Feb).
The old robot's code (with autos 7 and 8 locked at build 355) stays in `19109M-Regionals-26-27`; nothing here touches it.

## Robot (changed Dec 31, CAD NOT FINAL)
- 9 motors, 88 W: 4 drive, 2 lift (green, 2:1 for speed, ~49.5 in max), intake + sorter + both toggle turners (one 11 W), claw 5.5 W (port 8), 4-bar 5.5 W (port 20, on the lift, ~141 deg). 11 smart sensors, no intake distance sensor. All 21 ports used.
- **The autos are NOT locked and DON'T RUN**: `ROUTES_FIT_ROBOT = false` in config.hpp. They were planned for the old size, claw reach and zip tie start (there is no zip tie any more). When the final CAD numbers come: change the size and reaches in the planner and simulator, plan every run again, tests, then `true`.
- Claw: wide for stacks on the field (then close), narrow with the rollers on for wall stacks and the loader. In autos a 'W' pickup has to close BEFORE it gets there (runPlanned doesn't do that yet), and the claw is slower than the old piston (`FAST_GRAB_MS`).
- **Toggles** (`mlib/toggle.hpp`, `src/robot.cpp`): the opticals (9 left, 18 right) read the UPPER face. Turn = the lower face comes up, pull = the hidden outside face. The team's table: at our own two walls yellow -> PULL, their color -> TURN; at the other two walls yellow -> TURN, their color -> PULL. One face, back off, read again; opticals disagree = do nothing. Red's station wall is LEFT (-x) in our coordinates and the audience wall BOTTOM (-y). TEST THE TABLE ON A REAL TOGGLE. `TOGGLE_FACE_DEG` = MEASURE: nothing turns until then. PULL (autos on our side use it, it saves time): lift to `PULLER_LIFT_IN` (about 1.5 to 3), back up `PULL_BACK_IN` once, lift to `PULLER_FOLD_IN`, read again. Never two pulls without a new reading. It never pulls until those are measured.
- Where are we: from the picked auto's start spot (`placeAtStart`), then odometry + wall sensors for the whole match. NO driver button for the place or the toggles (the team's choice): in driver control a toggle sets itself when the robot stands at it (`ToggleWatch`); Up only switches that off / on. Practice without an auto: pick one while standing on its start spot.
- 3-wire: A front wedge (2 pistons, 1 solenoid), B arm flip (in = claw reaches down, out = piece stands up), C intake raise (also pops up 0.25 s when a cup is flipped), D / G / H switches, E and F free.
- 4-bar: all on the back. 0 deg = low, claw tucked in (start, pickups low); scores up and out the back, up to ~141. Exact angles come with the CAD.
- The numbers in `mlib/mechanism.hpp` (lift, 4-bar, claw, drop detection) are starting values.

## Field
- 1 tile = 23.8 in. Origin at field center, +X right, +Y away from the driver. Positions and heights in `include/field.hpp`.
- Autos are written for RED; on BLUE they run turned 180° (x and y flipped, heading + 180; the field is rotated, not mirrored). Use `goTo`, `turnTo`, `face`, `mx`, `my`, `mh` (in `src/autos.cpp`).

## Code layout
- `include/config.hpp`: every port, measurement and tuning number. `MEASURE` = placeholder, fill in from the real robot; never guess.
- `src/robot.cpp`: devices, the two IMUs averaged (`DualImu`), LemLib, lift (called cascade in the code), 4-bar, intake (also the toggle turners), motor claw, dropped piece alarms, wall resets.
- `src/autos.cpp`: the auto list. Started from 0; the team adds autos one at a time.
- `include/mlib/`: the team's own library (LemLib drives, mlib decides). Only math and logic, no PROS or LemLib inside; guide in its `README.md`. After changing it run `sh tests/run.sh`.
- **Planned runs** (A1, A2, A5, L1 to L5, B1 to B5, S183, S188): routes in `include/routes/`, MADE BY `docs/planner/make_code.py`, never edited by hand. `runPlanned` in `src/autos.cpp` drives them with mlib's `PathFollower`.
  - Planner: `search.cpp` (skills orders) or `match.cpp` (every 15 s order) -> `refine.cpp` (`-DMID` for match autos) -> `smooth.cpp -DRUN=A1` (tunes in the simulator) -> `make_code.py A1`. `include/zone.hpp`: our side of the Autonomous Line, room for the partner.
  - `sh tests/run.sh` simulates every run on 200 slightly different robots (battery, one strong side, wheel grip, start spot, noise): all must stay clean. Sideways sliding (`slide` in the test, grip per run in `make_code.py`) is PLANNED for the all omni drive (no middle wheels): measure it.
  - **A1** AWP alone: both toggles, 7 halves on 3 goals, partner only leaves the wall. **A2** most points: A1's exact path (the first 11 steps of A2.legs, keep them the same) + the wall stack by the left short goal, lands at about 14.8 s. **A5** short and slow.
  - The red-blue stacks on the corners of the midfield tape (ML, MB; red up): solid half of the cup at the bottom, so on a yellow stack they hide our half. They go ONLY on the middle goal. There one shows red (5 for us) AND blue (5 for them), so it's even in auto (SC3); it covers the yellow on top. At most ONE: a second one hides the first one's red. The other alliance may take them too (SG7b).
  - The team's list, each on the left (L) and turned over to the bottom (B). THEIR RULES: YELLOW NEVER GOES ON THE MIDDLE, only red-blue does; center stack before corner stack, along the line towards the loader, no way round a goal; as few pieces as possible on neutral goals (they can't be taken off again, SG10). **1** preload, move out. **2** 4 on alliance: preload, near wall stack, corner, center. **3** line stacks: preload, center, corner. **4** walls + lines: 6 halves on 2 goals, the normal AWP alone. **5** the ONLY one that uses the middle, for when it is needed: preload, red-blue on the middle, center, corner. CLAW FOR EVERY STACK, the intake only flips toggles (it is also faster). After a pickup score from that side of the goal and turn straight to the next stack; never drive back round the goal. Never edit B1 to B5: change the L one and run make_code.py for both.
  - L and B drive down the line, up to 7.5 in over it: the partner has to stay off the line. In a match EVERY neutral goal, the middle one too, starts with a pin.
  - Tried for A1 and slower: center and corner stack back to back down the line (12.9 s against 12.5).
  - **S183** (safe: TUNE FIRST): tall goal max 4, highest held piece 29.9 in up, one cluster pin (counted as 5: red half up). BARE PINS: loads 1, 2, 7. **S188**: max 5 per goal, 35.4 in up. BARE PINS: loads 1, 6, 7. Both refuse to start if the cascade can't reach.
- **`tools/auto.py`**: makes a new auto from one line of words (`new L7 "Name" "preload goal2, corner goal2, center goal2"`), tunes and tests it. The picker, the tests and the video titles read `docs/planner/runs.txt`.
- **`include/measured.hpp`**: how the real robot drives (from T4), for the robot and the simulator. PLANNED until T4 has run; then `python3 tools/auto.py tune all`.
- **`include/nudges.hpp`**: small fixes the TEAM makes (the replay page writes it on their laptop). Don't edit it here without asking: it would clash with theirs. Re-tuning a run changes its spots, so ask if its fixes should go.
- `src/blackbox.cpp`: records every auto and sends it to the laptop (`tools/wireless.py` over Bluetooth, or `pros terminal --output runs.csv` with the controller plugged in; SEND on the brain sends the last one again), and to the SD card if there is one; `tools/replay.html` replays them. The field can delete the auto task any time, so code the auto calls must never hold a lock for good.
- `tools/wireless.py`: one page (`python3 tools/wireless.py`, bookmark http://localhost:19109) that gets the newest code from GitHub, builds it, uploads it over the brain's own Bluetooth and shows the runs. The brain's Radio Type must be Bluetooth for it and **back on VEXnet for matches**: remind the team before events.
- **Color sort** (`include/mlib/colorsort.hpp` logic + numbers + tuning order, `src/colorsort.cpp` robot side): hold L2, one piece per press. It FLIPS pieces, it never throws them out: motor forward pulls in, reverse only turns the kicker back so the piece turns end for end. No outtake exists, don't write one. The team's rules: the optical decides everything, the seat switch (port D) counts for pins only, let go = motor off. Default yellow and clear first (first in = top). Not run on a robot yet.
- `src/ui.cpp`: pre-auto check screen + auto picker, the 30 s report after every auto, the controller screen.

## Workflow
- Bump `ui::BUILD` in `include/ui.hpp` with every change, and end every chat message with it (e.g. **Build 2**).
- Run `make` to check it builds. Tell the team `git pull` + `pros mu`.
- After every auto test, ask for a photo of the 30 s report on the brain, or `runs.csv`.
