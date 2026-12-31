# Dice arm: notes for Claude Code

Read `README.md` first: what this is, how to run it, how to get into the Pi, what is still open.

## Before anything that moves the arm
- It is a real, fast robot arm near people. Ask the person in front of it before **every** start, say what will move, and wait for them to say hands are clear. No countdowns or surprise starts.
- It falls when motor power or torque goes off. Do not switch torque off unless it is folded in its resting pose (about 0, -102, 80, 46 degrees).
- One program at a time may use the motors and camera. The page's service `dice-arm-panel` holds both: `sudo systemctl stop dice-arm-panel` before running a script on the Pi, `start` afterwards.
- These move the arm: `run.py`, `final_run.py`, `solo.sh`, everything in `tools/` except `look`-only maths (`fit_all.py`, `box_fit.py`), and the page's buttons. These don't: `info.py`, `test_picks.py`, `test_panel.py`, `panel.py --demo`, `run.py sim`.

## Where things are
- `work.py` finding, picking, box logic. `realarm.py` motors, limits, sag correction, stop. `kin.py` geometry. `cammodel.py` lens. `box.py` rim search and room for the hand. `toss.py` throws. `panel.py` + `panel.html` control page. `demo_arm.py` pretend arm.
- Frame: origin on the joint-1 axis at the height of the arm's base; x forward, y left, z up, metres, radians. The table is at z = -0.133. "Pitch" 90 degrees = fingers straight down.
- `calibration.json` = camera. `box.json` = last known place of the box; the program rewrites it.

## Easy to get wrong
- Joints 3 and 4 are assembled 135 and -45 degrees round; `ZERO` in `realarm.py` includes that plus small measured corrections. Do not "clean it up" to ROBOTIS' defaults.
- Changing a motor's operating mode reloads its own gains. The base joint then shakes; `hold()` sets calm ones again.
- The gripper jams at its fully open stop (1989). Stay at or below about 1906.
- Sizes marked as estimates in comments are estimates: finger opening in mm, the fingertips' 13 degree offset.
- The simulation uses a flat table and ideal motors. It has been too optimistic about throws; check on the arm.
- `STYLE` in `toss.py` is the throw the team liked. Keep it; add new ones beside it. With the printer mounted it would hit the printer.

## Working here
- Test without the arm first: `python3 test_picks.py 1 5` and `python3 test_panel.py`.
- The Pi has no password, on purpose; sign-in is by key. Do not add password-free remote login. Never commit Wi-Fi passwords, private keys or pictures with people in them.
- Say what was tried on the real arm and what only in simulation, in the README too.
