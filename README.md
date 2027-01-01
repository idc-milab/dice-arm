# Dice arm (MiLab)

A robot arm that finds a red die with its own camera, picks it up, and throws it back into a box (later: the printed bowl).
Everything runs on the arm's Raspberry Pi. No internet and no AI model are used while it runs: on 31.12.2026 it did a full round with the Pi's network switched off.

**בעברית, בקצרה:** מחברים סוללה, מחכים כדקה, ופותחים בטלפון או במחשב שעל ה-Wi-Fi של המעבדה את **http://dice-arm.local**. יש שם כפתורים: הרם, זרוק, סיבוב מלא, קפל ועצור. לסיום: "קפל ושחרר", ואז לנתק את הסוללה. **חשוב:** לא להזיז את הקופסה הרבה בין סיבובים, אחרת הזרוע לא מוצאת אותה.

## Getting into the Raspberry Pi

You only need this to change the code. To use the arm, the control page is enough and asks for no password.

| | |
|---|---|
| Name on the network | `dice-arm.local` (Wi-Fi `milab_idc`; it was 192.168.56.169 on 31.12.2026) |
| User | `milab` (can use `sudo` without a password) |
| Password | **There is none, on purpose.** Sign-in is by SSH key only. The one key that works today is on Omer's Mac (`~/.ssh/swarm_key`). |

**No key? Get in through the memory card.** Not tried yet on this Pi; it follows the notes inside the card's own files.
1. On your computer, make a key if you have none: `ssh-keygen -t ed25519`. Your public key is the one line in `~/.ssh/id_ed25519.pub`.
2. Fold the arm, shut the Pi down, disconnect the battery and take out the microSD card.
3. Put it in a computer and open the small drive called `bootfs`.
4. In the file `user-data`, find `ssh_authorized_keys:` and add a line below the one that is there, with the same spaces at its start: `  - ` followed by your public key.
5. In the file `meta-data`, change `instance_id: rpios-image` to `instance_id: rpios-image-2` (any new name). This makes the Pi read `user-data` again.
6. Card back in, battery on, wait 2 minutes, then `ssh milab@dice-arm.local`.

If that fails, make a new card with `setup/setup_card.sh` and `setup/pi_setup.sh` (Mac), copy this repository to `/home/milab/dice-arm`, and run `setup/install_panel.sh` on the Pi. Everything the arm needs is in this repository. **Better: whoever continues should add their key while someone with access is still around.**

## Run it

**Safety.** The arm moves fast, and it falls when the power goes off. Keep hands, cables and faces out of its reach. Only one program may drive it at a time. To stop it, press Ctrl-C (it holds still) or disconnect the battery (it drops).

1. The arm lies folded back in its resting pose, the OpenCR's USB cable is in the Pi, and the OpenCR's power switch is on.
2. Battery in. Nothing moves. After about a minute open **http://dice-arm.local** on a phone or computer on `milab_idc`.
3. Choose "in the box" or "on the table". Every moving button needs a second press ("hands clear?"). **Stop** works in the middle of a movement: the arm stays holding where it is; then press fold, which first lifts the hand straight up.
4. When done: press "קפל ושחרר" (fold and release), then shut the Pi down with `sudo poweroff` if you can sign in, wait 15 seconds, and disconnect the battery. With no way to sign in, disconnect it only after the arm is folded; pulling the power on a running Pi can, rarely, damage its card.

Anyone on the same Wi-Fi can open the page, move the arm and see its camera. The page starts with the Pi (`setup/install_panel.sh`, service `dice-arm-panel`). To try it with no arm at all: `python3 panel.py --demo`, then http://localhost:8000. `test_panel.py` checks it.

The page keeps the camera and motors to itself, so stop it before using the commands below: `sudo systemctl stop dice-arm-panel` (`start` brings it back).

| On the Pi, in `~/dice-arm` | Command |
|---|---|
| One round without the page | `PACE=1.8 python3 final_run.py` |
| Same, with the Pi's Wi-Fi off, after 60 s | `sudo systemd-run --unit=solo ~milab/dice-arm/solo.sh 60 1` (log and pictures in `solo-logs/`) |
| Only read the motors, moves nothing | `python3 info.py /dev/ttyACM0` |
| Shut the Pi down | `sudo poweroff` |

From a Mac instead: plug the OpenCR's USB cable into the Mac, `python3 -m venv .venv && .venv/bin/pip install -r requirements.txt`, then `.venv/bin/python run.py`. Pictures still come from the Pi through `pi.sh`, which needs the SSH key. `run.py sim` runs a simulation with no arm.

## Known problem: the box was moved

On 31.12.2026 the page was used on the real arm for the first time: it picked and threw, but **only 1 of 5 pick attempts worked, after the box had been moved** while packing. The box is clear plastic, and the arm mistook the edge of the table for its rim. Until this is solved, keep the box where it stood, or find it again with `tools/box_look.py` and `tools/box_fit.py`. The final bowl will be fixed to the robot, so this should go away with it.

**A fix is waiting in the branch `moved-box-fix`, not yet tried on the real arm.** It shows the place where the arm expects the box as a green outline on the page's picture, so you can slide the box onto it; it follows small shifts more steadily; and it adds a shut-down button. In saved pictures it followed shifts of up to 3 cm to within 4 mm. Finding a box that was moved further by itself did not work well next to the table's corner. To install it, copy that branch to the Pi and run `setup/install_panel.sh` there (needs sign-in to the Pi).

The version on the Pi is the one tagged `ran-on-pi-2026-12-31`.

## Hardware

- ROBOTIS OpenMANIPULATOR-X type arm, five XM430-W350-T motors (IDs 11 to 14, gripper 15, 1 Mbps, 12 V), Makita 18 V battery.
- OpenCR board. It passes commands through to the motors, so nothing has to be flashed. Its program is saved in `opencr/`.
- Raspberry Pi 4 (8 GB). Camera: OV5647 with a very wide lens, mounted upside down. Its flat cable is creased and needs care; if the camera disappears, push both ends in again with the battery off.
- The base joint has about 0.8 degrees of play. The motors' default settings make it shake; `realarm.py` sets calmer ones. Worth checking its screws.
- White finger covers were removed: bare fingers hold the die better.

## How it works

`detect.py` finds red, `cammodel.py` corrects the lens, `box.py` finds the box rim (190 x 172 mm, walls 92 mm) and checks that the hand fits, `kin.py` is the arm's geometry, `realarm.py` drives the motors with force limits, `work.py` puts it together, `toss.py` is the throw. Calibration is in `calibration.json`. If the camera, gripper or a joint is moved, redo it: `tools/look_around.py`, `tools/look_more.py`, `tools/fit_all.py`.

The box may slide up to about 3 cm between rounds. If it was moved further: `tools/box_look.py`, then `tools/box_fit.py` (its corners are typed in by eye).

## What was measured on 31.12.2026

- Open table: 9 of 9 picks in the last two test runs, including a die dropped from the air, 9 to 15 s each.
- Box: picks and throws work; three full rounds in a row from the resting pose, the third started from the Pi. The die often stops near a wall. The arm then pulls it to the middle first, which does not work from every corner.
- Pi alone, network off, 3 runs: 1 full success; 1 refused because the die was too close to a wall; 1 missed a die set at a hard angle.

## Next steps

1. **Die at about 45 degrees (first thing to solve).** In the miss, the fingers came down on both sides, closed completely, and the die shot 39 mm straight away from the arm with no sideways movement. So it was squeezed out by its corners, as Omer feared; the fingers did not land on top of it. They were open an estimated 37 mm; the diagonal of a 25 mm die is 35 mm at most. Added since: a wider opening for corner-on dice and an automatic second try. The one run after that succeeded at the first try, so **neither has been proven at 45 degrees**. Ideas: soft or notched finger pads, turning the die first with a light pull, aiming a few mm further out.
2. **Measure success by angle:** many picks at 0, 15, 30 and 45 degrees.
3. **Printer (Or, planned for the week after 31.12.2026).** The table throw (`STYLE`) would hit the printer; `STYLE_PRINTER` clears it in simulation only. Measure where the printer really sits first.
4. **Final bowl,** rounded so the die never rests where the hand can't reach. In the design file its wall is 60 mm; the hand's 13 cm wide wings pass above that. Replace the box in `box.py`/`box.json`.
5. **Electromagnet,** only if step 2 shows it is needed. Two 12 V magnets are in the lab.
6. **Read the number on the die.** The unpainted holes are readable by eye in the arm's pictures from the looking pose and from above. A quick first count got 4 of 8 pictures right, so it needs real work; painting the holes matt white should make it much easier.
7. A shut-down button on the page, and a hotspot for places without `milab_idc`.
