# Dice arm (MiLab)

A robot arm that finds a red die with its own camera, picks it up, and throws it back into a box (later: the printed bowl).
Everything runs on the arm's Raspberry Pi. No internet and no AI model are used while it runs: on 31.12.2026 it did a full round with the Pi's network switched off.

**בעברית, בקצרה:** הזרוע מוצאת קובייה אדומה, מרימה אותה וזורקת לקופסה. הכול רץ על הרסברי פאי של הזרוע, בלי רשת. להפעלה: "Run it". גישה לפאי: "Getting into the Raspberry Pi". מה לעשות הלאה: "Next steps".

## Getting into the Raspberry Pi

| | |
|---|---|
| Name on the network | `dice-arm.local` (Wi-Fi `milab_idc`; it was 192.168.56.169 on 31.12.2026) |
| User | `milab` (can use `sudo` without a password) |
| **Password** | **NOT SET YET.** Right now only an SSH key on Omer's Mac opens it (`~/.ssh/swarm_key`). See below. |

If you have neither the password nor the key, you are not locked out. Take the microSD card out of the Pi, put it in any computer and open the small `bootfs` drive:
1. In `user-data`, add your own public key under `ssh_authorized_keys`.
2. In `meta-data`, change `instance_id: rpios-image` to any other name. The Pi then applies the file again at the next start.

This route follows the notes in the card's own files; it has not been tried on this Pi. Making a completely new card: `setup/setup_card.sh`, then `setup/pi_setup.sh`.

## Run it

**Safety.** The arm moves fast, and it falls when the power goes off. Keep hands, cables and faces out of its reach. Only one program may drive it at a time. To stop it, press Ctrl-C (it holds still) or disconnect the battery (it drops).

1. Battery in, OpenCR power switch on. The OpenCR's USB cable goes to the Pi.
2. The arm lies folded back in its resting pose.
3. On the Pi: `cd ~/dice-arm`

| What | Command |
|---|---|
| One round: find the box and the die, pick, throw, fold back | `PACE=1.8 python3 final_run.py` |
| Same, with the Pi's Wi-Fi off, after 60 s | `sudo systemd-run --unit=solo ~milab/dice-arm/solo.sh 60 1` (log and pictures in `solo-logs/`) |
| Die on the open table, Enter = pick, Enter = throw | `python3 run.py` |
| Only read the motors, moves nothing | `python3 info.py /dev/ttyACM0` |
| Shut the Pi down before removing the battery | `sudo poweroff` |

From a Mac instead: plug the OpenCR's USB cable into the Mac, `python3 -m venv .venv && .venv/bin/pip install -r requirements.txt`, then `.venv/bin/python run.py`. Pictures still come from the Pi through `pi.sh`, which needs the SSH key. `run.py sim` runs a simulation with no arm.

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
6. A real button instead of a command, and starting by itself when the Pi powers up.
