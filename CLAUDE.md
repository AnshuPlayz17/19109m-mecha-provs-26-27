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
- **S188** (188 skills, max 5 pieces per goal): the route is `include/skills188.hpp`, MADE BY `docs/planner/` (`search.cpp` tries orders, `refine.cpp` and `smooth.cpp` tune it, `make_code.py` writes it), never edited by hand. `runPlanned` in `src/autos.cpp` drives it with mlib's `PathFollower`. `sh tests/run.sh` simulates the whole run on 200 slightly different robots: it must stay clean (it includes sideways sliding of the all omni drive: `slide` in the test and `grip` in `DriveLimits` are PLANNED, measure them; `docs/planner/skills188-grippy-wheels.legs` is the route for a drive with grippy middle wheels, slide 150 / grip 130). It refuses to start if the cascade can't reach (35.4 in to the bottom of the held piece). Loads 1, 6 and 7 are BARE PINS, 2 to 5 stacks.
- **S183** (the safe run: TUNE THIS ONE FIRST; 183 skills): same tools, route `include/skills183.hpp`. 5 on Goals 2 and 3, 4 on the tall goal (the first is a cluster pin, counted as 5: red half up), 2 on each short goal; the highest held piece is only 29.9 in up. Takes curves slower (`SKILLS_183_GRIP`) and its test robots are worse (battery 8% down, 30% less grip). Search it with `PINS=1 CAP=4 GRIP=42`, build the tuner and the test with `-DRUN=183`. Its BARE PINS are loads 1, 2 and 7 (not the same as S188!), 3 to 6 are stacks.
- `src/blackbox.cpp`: records every auto and sends it to the laptop (`tools/wireless.py` over Bluetooth, or `pros terminal --output runs.csv` with the controller plugged in; SEND on the brain sends the last one again), and to the SD card if there is one; `tools/replay.html` replays them. The field can delete the auto task any time, so code the auto calls must never hold a lock for good.
- `tools/wireless.py`: one page (`python3 tools/wireless.py`, bookmark http://localhost:19109) that gets the newest code from GitHub, builds it, uploads it over the brain's own Bluetooth and shows the runs. The brain's Radio Type must be Bluetooth for it and **back on VEXnet for matches**: remind the team before events.
- `src/ui.cpp`: pre-auto check screen + auto picker, the 30 s report after every auto, the controller screen.

## Workflow
- Bump `ui::BUILD` in `include/ui.hpp` with every change, and end every chat message with it (e.g. **Build 2**).
- Run `make` to check it builds. Tell the team `git pull` + `pros mu`.
- After every auto test, ask for a photo of the 30 s report on the brain, or `runs.csv`.
