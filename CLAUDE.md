# 19109M rebuild (Override 2026-27)

PROS 4.2.2, LemLib 0.5.6, liblvgl 9.2. Code for the REBUILT robot (target early Feb).
The old robot's code (with autos 7 and 8 locked at build 355) stays in `19109M-Regionals-26-27`; nothing here touches it.

## Field
- 1 tile = 23.8 in. Origin at field center, +X right, +Y away from the driver. Positions and heights in `include/field.hpp`.
- Autos are written for RED; on BLUE they run turned 180° (x and y flipped, heading + 180; the field is rotated, not mirrored). Use `goTo`, `turnTo`, `face`, `mx`, `my`, `mh` (in `src/autos.cpp`).

## Code layout
- `include/config.hpp`: every port, measurement and tuning number. `MEASURE` = placeholder, fill in from the real robot; never guess.
- `src/robot.cpp`: devices, the two IMUs averaged (`DualImu`), LemLib, cascade (3 motors), intake (also runs the toggle arm), claw, wall resets.
- `src/autos.cpp`: the auto list. Started from 0; the team adds autos one at a time.
- `include/mlib/`: the team's own library (LemLib drives, mlib decides). Only math and logic, no PROS or LemLib inside; guide in its `README.md`. After changing it run `sh tests/run.sh`.
- **Planned runs** (A1, A2, A5, L1 to L4, B1 to B4, S183, S188): routes in `include/routes/`, MADE BY `docs/planner/make_code.py`, never edited by hand. `runPlanned` in `src/autos.cpp` drives them with mlib's `PathFollower`.
  - Planner: `search.cpp` (skills orders) or `match.cpp` (every 15 s order) -> `refine.cpp` (`-DMID` for match autos) -> `smooth.cpp -DRUN=A1` (tunes in the simulator) -> `make_code.py A1`. `include/zone.hpp`: our side of the Autonomous Line, room for the partner.
  - `sh tests/run.sh` simulates every run on 200 slightly different robots (battery, one strong side, wheel grip, start spot, noise): all must stay clean. Sideways sliding (`slide` in the test, grip per run in `make_code.py`) is PLANNED for the all omni drive (no middle wheels): measure it.
  - **A1** AWP alone: both toggles, 7 halves on 3 goals, partner only leaves the wall. **A2** most points: A1's exact path (the first 11 steps of A2.legs, keep them the same) + the wall stack by the left short goal, lands at about 14.7 s. **A5** short and slow.
  - The stacks on the corners of the midfield tape (ML, MB) are NOT used: their cup has the solid half at the bottom (the team checked), so on a goal it hides our yellow half and shows a blue one. The planner knows them only as obstacles (`-DMID`; `MAXMID=0` for `match.cpp`).
  - The team's list, each on the left (L) and turned over to the bottom (B): **1** preload, move out. **2** preload, wall, corner and middle stack, all on the alliance goal. **3** preload + both line stacks. **4** both wall stacks + both line stacks. Never edit B1 to B4: change L1 to L4 and run make_code.py for both.
  - **S183** (safe: TUNE FIRST): tall goal max 4, highest held piece 29.9 in up, one cluster pin (counted as 5: red half up). BARE PINS: loads 1, 2, 7. **S188**: max 5 per goal, 35.4 in up. BARE PINS: loads 1, 6, 7. Both refuse to start if the cascade can't reach.
- `src/blackbox.cpp`: records every auto and sends it to the laptop (`tools/wireless.py` over Bluetooth, or `pros terminal --output runs.csv` with the controller plugged in; SEND on the brain sends the last one again), and to the SD card if there is one; `tools/replay.html` replays them. The field can delete the auto task any time, so code the auto calls must never hold a lock for good.
- `tools/wireless.py`: one page (`python3 tools/wireless.py`, bookmark http://localhost:19109) that gets the newest code from GitHub, builds it, uploads it over the brain's own Bluetooth and shows the runs. The brain's Radio Type must be Bluetooth for it and **back on VEXnet for matches**: remind the team before events.
- `src/ui.cpp`: pre-auto check screen + auto picker, the 30 s report after every auto, the controller screen.

## Workflow
- Bump `ui::BUILD` in `include/ui.hpp` with every change, and end every chat message with it (e.g. **Build 2**).
- Run `make` to check it builds. Tell the team `git pull` + `pros mu`.
- After every auto test, ask for a photo of the 30 s report on the brain, or `runs.csv`.
