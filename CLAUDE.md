# HAEBOT Web App

Web command center for the HAEBOT robot: an SO-101 dual-arm mobile robot on a mecanum base with a Jetson Orin Nano. One operator controls the whole robot from a browser over the Jetson's own Wi-Fi hotspot. Offline, no router, nothing installed on the laptop, zero cost.

**Read `docs/HANDOVER.md` before doing anything.** It holds the decisions, the current state and the next jobs.

## Working with the user

- The user took this project over from another developer and is a beginner in networking and Linux. Use plain words. Give one step at a time. Put commands in their own code blocks. Use tables.
- The user wants to **talk and decide before anything is built**. Propose, wait for a yes, then build.
- Deadline: a working demo on **20 November 2026**.
- Steps that need `sudo` (apt, systemd, NetworkManager, udev) are run by the user. Give the command and explain it.

## Safety

- This is a real robot. Never start anything that moves wheels or arms without telling the user first and getting a yes.
- First wheel tests are done with the robot lifted on blocks. Arms can fall when torque is switched off.
- Never weaken the safety rules in `robot_server/control.py` (dead-man, heartbeat stop, E-STOP latch, one operator) or the obstacle stop in `robot_server/guard.py` without the user agreeing.

## Secrets and big files

- The GitHub repo was **public** on 18 Nov 2026. Never commit PINs, passwords, API keys, Wi-Fi passwords, usernames or device serial numbers.
- Before pushing any old code, search it for keys (`AIza`, `API_KEY`, `password`).
- Models, datasets, videos and virtual environments never go into git (GitHub rejects files over 100 MB).

## Run and test

```bash
./run.sh            # mock robot, https://localhost:8080, sign in with PIN 0000
./run.sh robot      # real robot, needs ROS 2; asks for the one PIN
.venv/bin/pip install -r requirements-dev.txt && .venv/bin/python -m pytest
```

## Layout

| Path | Content |
|---|---|
| `robot_server/control.py` | Operator lock, PIN, E-STOP, watchdog, speed limits. Pure logic with tests |
| `robot_server/stopmeter.py` | Stop meter for the test forms: each stop's time to command zero, time to still, distance and creep (System tab, `/api/stops.csv`). Pure logic with tests. Procedure: `docs/TESTING.md` |
| `robot_server/guard.py` | Obstacle stop of the web server: lidar points limit the speed in each direction (stops 20 cm before an obstacle; turning and backing away stay free). Pure logic with tests. On by default, the operator can switch it off on the Drive tab, `KIRO_GUARD=0` starts with it off |
| `robot_server/lidar_setup.py` | Lidar setup (on the Robot setup page): mounting angle and the robot's own parts the lidar sees (self mask), saved to `~/so101/config/lidar.env` (`LASER_YAW`, `LIDAR_MASK`, `OBSTACLE_STOP=1`). Pure logic with tests. Nothing moves |
| `robot_server/map_runner.py` | The "Start the map" button (job `map`, `Robot.live_map`): lidar, depth camera and `so101_nav` with `drive:=false`, so it never drives by itself. With the wheel board plugged in its wheel program runs too and the person drives with the sticks; without it the map is built standing still. Follows the camera's USB speed and starts a camera again that was re-plugged or hangs. "Start with auto drive" (wheel board needed) starts it with `--drive`: then "Roam" (job `roam`, `so101_nav roam`, picks its own goals within 3 m of where it started) which drives by itself at once (user's choice 24 Dec 2026, no holding; "Pause" / "Move" switches it). While it moves the page sends `nav_hold` 10/s -> `/drive_gate/hold`, like holding the gamepad's RB: operator only, never during E-STOP, and a lost connection stops it within 0.5 s. so101_nav stays view only until `~/so101/config/autonav_robot.yaml` has `measured: true` and the lidar setup is done. Desktop version: `~/so101/autonav_gui.py` |
| `robot_server/navmap.py`, `web/navmap.js` | "Live map" on the control page: the 3D map, robot and planned way of `so101_nav` (`~/ros2_ws/src`), and "Depth": the Gemini's depth picture in colours (`/camera/depth.mjpg`). View only, the map through its own WebSocket `/ws/map`, so a slow viewer never holds up the control loop. Map and depth topics are received only while somebody looks. While `so101_nav` runs, the page's base start is refused, the regular servo check leaves the wheel board alone, and after an E-STOP the measured wheel speed is watched instead of opening the board a second time (switched off as before if a wheel still turns) |
| `robot_server/base.py` | `MockBase` and `RosBase` (publishes `/cmd_vel_raw` into the old lidar guard, `/e_stop`, voice topics; reads `/odom`) |
| `robot_server/robot.py` | Arms, teleop, skills, voice, health, shutdown. Starts the OLD programs in `~/so101` |
| `robot_server/jobs.py` | Child processes with device locks (one program per arm port or camera) |
| `robot_server/camera.py` | MJPEG preview, device lookup through the old `cams_config.py` |
| `robot_server/leader_relay.py`, `leadermath.py` | Two ways to drive the arms with leaders: one leader per arm (right leader -> right arm, left leader -> left arm; teleop, laptop leaders, Studio recording) and, since 24 Nov 2026 again, a copy mode: ONE leader on the Jetson (the grey one, the right-leader board) moves both arms the same way through `leader_relay.py` and the old `twin_bridge.py` (offsets per FOLLOWER arm in `~/.config/kiro-webapp/follow_offsets.json`, used by every leader path: copy mode, laptop leaders, Teleop and Studio recording through `lerobot_patch.apply(args)`; since 14 Dec 2026 it turns the grey arm's wrist round). Leaders: grey = right-leader board, yellow = left-leader board (recalibrated 24 Nov) |
| `robot_server/servo_sync.py` | Before the twin bridge switches arm motors on: every target = the motor's current position (after power-up the targets are 0, and a recalibration makes old targets wrong: the arm would flip). Refuses to start if a motor does not answer |
| `robot_server/board_fix.py` | A servo board that hangs (its port never opens, mostly behind the USB hub): the server finds it and re-plugs its USB once in software through the root helper `deploy/kiro-board-replug` (deploy/README.md 6c), then retries; the page says "restarted" or "move its USB to a port on the Jetson". Never touches a port a program uses. Nothing moves |
| `robot_server/wheel_stop.py` | E-STOP wheel check after the wheel program stopped: a wheel still turning gets speed 0 and torque off. Never starts a wheel |
| `robot_server/servo_probe.py` | Read-only servo voltage / temperature / current, run as a short subprocess; also each board's USB port, the motor IDs that do not answer and the servo boards plugged in without a name (`_unnamed`, only listed, never opened), shown in the dashboard's system check. `outside_programs`: arm programs the server did not start (the old test hub's recording, Teleop, calibration); while one runs the board check keeps off the arm boards and, while it records or runs a skill, the camera previews let go of the cameras (`Robot._outside_watch`) |
| `robot_server/servo_tool.py` | Servo tester commands, reusing the old `so101_servo_tester.Bus` |
| `robot_server/setup.py`, `setup_logic.py`, `setup_tool.py` | Robot setup page (9-10 Dec 2026): each part (right arm, left arm, wheels, leader arms) is set up by plugging its motor cables in one at a time; each new motor gets the next number (arm 6 down to 1, so factory ID 1 is handed out last; wheels front-left 9, front-right 10, rear-left 7, rear-right 8), missing motors can be skipped and added later, then the board gets its name through the old registration program `~/so101/run_device_setup.sh` (applies without a password through its root helper). Also the wrist cameras, lidar, gentle arm test, slow wheel test, LeRobot calibration (needs all 6 motors). `setup_logic.py` is pure logic with tests |
| `robot_server/wizard_runner.py` | Runs one step of the old `hw_test_wizard.py` without a screen |
| `robot_server/recorder.py`, `record_runner.py` | Studio page: records demonstration datasets with the old recorder (LeRobot's `lerobot-record`, set up like `~/so101/record_gui.py`), checks before recording, next / again / stop / force stop, a copy before adding episodes, `pack_dataset.sh` for upload |
| `robot_server/training.py` | Studio training files: dataset packages and trained models (arm, steps), checks and installs a model zip uploaded from the browser, model zip download, delete only inside its own folder. Two-arm / left-arm models cannot be played. See `docs/TRAINING.md` |
| `robot_server/colab.py` | Studio "Train in Colab": the robot (internet through its LAN cable) sends the dataset to the Colab notebook's temporary Cloudflare address and fetches the trained model back, then installs it through `training.py`. Outgoing calls only, to `*.trycloudflare.com` |
| `robot_server/main.py` | FastAPI app, WebSocket `/ws`, `/camera/<key>.mjpg`, serves `web/`, Training file downloads and the model upload (engineer token), Robot setup camera pictures `/api/setup/snap/<video>.jpg` |
| `web/studio.html`, `studio.js` | Training page (called Studio before 9 Dec 2026, then "Data & Training"; file names kept): recording training data, training a skill in Google Colab (package and download, model upload, training files). Locked until this page has control (same PIN) |
| `web/setup.html`, `setup.js` | Robot setup page (own link in every top bar): New devices (a board or camera plugged in without a name: one click names it, old broken names never block), Parts (Set up / Add motors / Start over, Skip, Finish for now), Cameras (main, right arm, left arm), Lidar (obstacle stop on / off switch, lidar position), Calibration, and "forget devices that are not plugged in". Moves ask first (confirm token); moves and ID writes are refused during E-STOP |
| `colab/make_notebook.py` | Writes `colab/so101_train_colab.ipynb`, the Google Colab training notebook the Studio opens (run it after a change; a test checks they match) |
| `calibration_and_motor_setup/` | Terminal scripts (20 Dec 2026), run with `~/lerobot-venv/bin/python`: both ask the part (right arm, left arm, right leader, left leader; `set_motor_ids.py` also wheels); `calibrate_arm.py` uses the board with the part's name, otherwise the board is found by unplugging and replugging its USB (`find_board.py`, like lerobot-find-port; an unnamed board gets the part's name). `set_motor_ids.py` gives motor IDs one motor at a time (wheels right front 10, right back 8, left front 9, left back 7), `calibrate_arm.py` checks, copies (motors -> file) or makes a new calibration by hand with torque off; each joint is centred from its ends (`calib_math.py`), and `calibrate_arm.py right_arm new` skips the menu; it warns when a joint travelled clearly less than usual or a whole circle, and skips a single wrong reading. Nothing moves. Never calibrate with plain `lerobot-calibrate` (the old test hub's Calibrate button now runs `calibrate_arm.py`; its record tabs start `robot_server/lerobot_record_runner.py` and its check wizard `teleop_runner.py`); Teleop and Studio recording refuse a calibration with a whole-circle or few-step joint (`leadermath.cal_problems`, checked in `lerobot_patch.apply`) |
| `tests/fake_so101/` | Pretend camera list for mock mode: `KIRO_SO101_DIR=tests/fake_so101 ./run.sh` shows test pictures and never opens a real camera |
| `web/` | Plain HTML, CSS, JavaScript. `style.css` holds the look of both pages (colour tokens at the top). `i18n.js` holds every string in English and Korean, `feetech.js` reads the leader arm over Web Serial (read only). No build step, no CDN |
| `deploy/` | Hotspot script, systemd unit, shutdown sudoers rule, robot setup steps |
| `docs/` | Handover, architecture, plan, to-do list |

## Conventions

- Keep the page free of build tools. Libraries come from cdnjs but are **stored in `web/vendor/`** (the hotspot has no internet); see `web/vendor/README.md` for versions and checksums.
- Every string shown in the page must exist in English and Korean (`web/i18n.js`).
- Look (chosen by the user 20 Nov 2026, after trying a lime/lilac look): quiet and neutral. Near-black or white surfaces, **one blue accent**, Inter for all text, flat controls, no gradients or glows, a **dark and a light theme** (tokens at the top of `web/style.css`, `web/theme.js`). Blue = interactive, green = live, amber = needs attention, red only for E-STOP. Icons: Remix Icon. Charts: Chart.js, colours from the `--series` palette. Dashboard: 2 x 2 live boxes (main camera, lidar, both hands) with the live server log in a terminal window on the right, then stats and charts. Tools on the control page live in the dock's four tabs.
- Add a test for every change to the control logic.
- The repo on the Jetson is `~/Desktop/kiro-webapp`. The old code is `~/so101` (its own git repo, branch `master`), backed up to the **private** GitHub repo `incom8134-web/so101-jetson` (all branches, 19 Nov 2026). The Jetson is logged in to GitHub with `gh` (device login).
- Claude Code skills live in `.claude/skills/` (`impeccable` for design work, `skill-test-skill`).
- Never re-implement what the old code does. Start its scripts as jobs (`robot_server/robot.py`).
- The old robot notes on the Jetson (`CLAUDE.md` in the old code folder, probably `~/so101`) are the source of truth for hardware facts: device names, servo IDs, voltages, known problems.
