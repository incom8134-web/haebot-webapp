# Handover (18 November 2026)

> **Update 25 Dec 2026, evening: port health in the system check.** The dashboard's system check now shows each servo board's USB port ("USB 2.2.1", the same numbers as the Robot setup page), which motors do not answer ("Motors 5, 6 do not answer"), a line for every servo board plugged in without a name, and a power hint that fits this robot ("check this part's power supply", not "5 V": the leaders run on 12 V adapters, the arms on the battery). All from `servo_probe.py`, which the server already runs every few seconds; nothing new opens a board. The "plug in to name" flow (choose the part first, then plug it in) was discussed and left for later: "New board found" already names a new board with one click.
>
> **Update 25 Dec 2026: wrong start pose in Teleop after calibrating.** All four parts had been calibrated with the old panel's button, which ran plain `lerobot-calibrate`. It takes each joint's middle from the pose held at Enter, so three wrists (right arm, both leaders) crossed the sensor's 0/4095 seam and got the whole circle, and the left arm's base (152 deg instead of about 240) and gripper (20 steps) were not moved to both ends. On top of that, `follow_offsets.json` still turned the right base by -26 deg (measured for the 24 Dec calibration). Fixes: the old panel's Calibrate button runs `calibrate_arm.py <part> new`; `calibrate_arm.py` uses the board with the part's name (no unplugging), asks to hold the arm before the motors switch off, and warns when a joint travelled clearly less than usual; Teleop and Studio recording refuse a calibration with a whole-circle or few-step joint before any port opens (`lerobot_patch.refuse_broken_calibration`); the -26 deg base offset was removed (wrist scale -1 kept, backup `follow_offsets.json.bak_20261225_before_recalib`).
>
> **Update 14 Dec 2026, night: the grey arm's wrist follows the leader everywhere.** The grey (right) arm's wrist motor counts the other way round from both leaders and the black arm. `~/.config/kiro-webapp/follow_offsets.json` (`{"right": {"wrist_flex": {"scale": -1}}}`) belongs to the FOLLOWER arm and is now used in every path where a leader drives an arm: copy mode (`leader_relay.py`), leader arms on the laptop (`robot.py` `leader_pos`), one- and two-arm Teleop (`teleop_runner.py`) and Studio recording (`record_runner.py`). In LeRobot, `lerobot_patch.apply(args)` turns the leader's reading round for the arm it drives (`leadermath.leader_follows`, also a swapped leader). The arm always gets its own numbers, so its calibration file, the fold / wave poses, datasets and skill playback are unchanged. Checked with tests and with the real LeRobot 0.6.1 buses in memory (no port opened); not yet tried on the arm.
>
> **Update 14 Dec 2026, evening: leaders swapped on one cable, hung boards.** Teleop for one arm uses its own leader when it is plugged in, else the other one (`leadermath.pick_leader`); copy mode takes the grey leader first, else the yellow one. The Arms tab says which leader is used ("Grey leader (robot USB) → Right arm"). This works once each leader board has its name (Robot setup, one click). A servo board that hangs (its port never opens) is found and re-plugged once in software by `robot_server/board_fix.py` through the root helper `deploy/kiro-board-replug`, which the user installs once with sudo (deploy/README.md step 6c); without it the page asks to re-plug by hand. Not tried on the real robot: the helper is not installed yet.
>
> **Update 14 Dec 2026: plug in and click.** The Robot setup page notices a servo board or wrist camera plugged in without a working name (the server compares the USB device list every second while the engineer tools are open and scans again by itself, read only) and shows "New board found" (Grey leader = right_leader, Yellow leader = left_leader, Right arm, Left arm; a wheel board: Wheels) or "New camera found" with its picture (Right hand, Left hand). One click names it through the old registration program (`--assign`, cameras with `--twin`: the wrist cameras all report the same serial, so they are told apart by USB port). The program's own `--apply` refused every new name while the old robot's wrist cameras (registered by an empty USB port) were in the file, so the web app now applies with `setup_tool.py apply`: the old program's own functions, but an old name that is already in /etc/udev unchanged is kept as it is and never blocks (`setup_logic.apply_blockers`). `~/so101` is unchanged. A board that echoes every byte (PR #30) is shown as a faulty board, never as a new arm. Checked in mock mode in the browser; on the real robot only read-only (old apply refuses, new apply has no blockers, both wrist cameras listed as new).
>
> **Update 9 Dec 2026: new robot, Robot setup page.** The Jetson now sits in a NEW robot (new arms, new boards, Gemini 336); the user wants the old robot's datasets kept but none of its IDs or settings. New page `setup.html` (top-bar link "Robot setup", engineer only): it scans the boards (motor IDs, several motors on one ID, missing motors), names arms by moving them by hand, sets motor IDs (one motor on the board), finds the wheels by turning them and renumbers them to the standard (front-left 9, front-right 10, rear-left 7, rear-right 8; arms 1-6), names the wrist cameras by their picture and the lidar, runs a gentle arm test and a slow wheel test, and LeRobot calibration (a calibration counts only if it is newer than the day that arm was named). Names go through the old registration program, which applies without a password (root helper `/usr/local/sbin/so101-apply-udev`, installed 7 Dec). "Forget devices that are not plugged in" removes the old robot's registrations (backups kept by the program). The Studio is renamed **Training** (file names unchanged) and its lidar setup moved to Robot setup. Hardware state on 9 Dec: wheels set to 9/10/7/8 and tested on blocks (slow, then 30 s at top speed); both arms answer on 1-4, white arm 5-6 missing, black arm 6 missing and its motor 5 did not turn with any joint; the wheel board only works on a USB port of the Jetson itself. Tried with the pretend robot in the browser; the real boards were only scanned (read only) from the new tool.
>
> **Update 18 Nov, evening (session on the Jetson).** Version 0.2 now runs on the Jetson from `~/Desktop/kiro-webapp`. New page (Swiss style, English / Korean), live camera, and buttons for base, arms, teleop, skill, voice, health and shutdown, all starting the old scripts in `~/so101`. Web driving now goes to `/cmd_vel_raw` through the old lidar guard, so `twist_mux` was dropped. Version 0.5 (19 Nov) simplifies the page, shows the two hand cameras under the main camera, fixes keyboard driving (movement keys alone, arrows too), adds the leader arm on the laptop (Web Serial over https 8443, through twin_bridge) and a Wave button. Version 0.4 adds base quick commands, a guard-distance choice, the engineer tools (servo tester, 13-step check wizard, own PIN), and fixes Ctrl+C so the server always stops the programs it started. Not yet done: data recording (skipped for now on the user's request), moving wheels or arms from the page (power was off), GitHub backup of `~/so101` (needs a private repo and git login on the Jetson), laptop remote arm control, English voice. Sections below are the original cloud handover; section 4 is out of date.

> **Update 20 Nov, evening: Train in Colab (one click).** With a LAN cable from the router into the Jetson (its hotspot shares the internet), the Studio's **Train in Colab** button packages the dataset and opens Colab; after Run all, the notebook's **Connect to the robot** link (Cloudflare quick tunnel, one-time key) lets the robot send the dataset and later fetch and install the model by itself. Only Colab signs in to Google. The manual way stays. `robot_server/colab.py`, details in `docs/TRAINING.md`.
>
> **Update 20 Nov, training loop in the Studio (branch `claude/colab-training-a49c01`).** The Studio page has a new section "Train a skill": package a dataset and download it (.tar.gz + .sha256), put it in Google Drive, open the training notebook (`colab/so101_train_colab.ipynb`, LeRobot 0.6.1 ACT, 20,000 steps) in Google Colab, download the model zip, upload it in the Studio (checked, then installed as `~/policies/<name>/pretrained_model`), play it from Autonomous skills. "Training files" lists datasets, packages and models with download and delete (hold to confirm). Models trained on both arms or the left arm are listed but cannot be played. The old notebook's cell 3 was a SyntaxError; the new one fixes it. Mock mode now keeps its models in `~/.cache/kiro-webapp/mock_policies`. Details and what still needs a real test: `docs/TRAINING.md`.
>
> **Update 20 Nov, one leader records both arms.** There is no left leader arm. Studio's recorder now lets the silver arm (the right leader) drive the green arm alone or both arms: `record_runner.py` wraps LeRobot's leader (`leadermath.one_leader_action`, LeRobot 0.6 values are degrees) and applies `follow_offsets.json` (green wrist +123 deg). For both arms it first copies `left_follower.json` / `right_follower.json` to LeRobot's two-arm files `so101_left.json` / `so101_right.json` (old ones kept as `so101_*_before_*.json`). Before every recording the motor targets are synced (`servo_sync.py`). Playing a two-arm skill is not built yet (the skill runner drives the right arm only).
>
> **Update 20 Nov, E-STOP (user's decision).** E-STOP now also kills teleop (before, teleop stayed), freezes the arms (arm_tuck --hold), stops the wheel program and then checks every wheel's speed (wheel_stop.py; a wheel still turning is switched off). About 2 s later both arms fold home by themselves, slowly (arm_tuck --tuck; the left arm only when allowed). Pressing E-STOP again while they wait or fold cancels it and they stay frozen. `KIRO_ESTOP_FOLD_S=0` turns the auto-fold off. A physical 12 V stop switch is still recommended.
>
> **Update 20 Nov, Studio page (merged into main on 20 Nov at the user's request).** New page `studio.html` ("Studio" / "스튜디오", lock icon in the top bar of both pages) for recording demonstration datasets, protected by the engineer PIN. The engineer tools (guard distance, servo tester, check wizard) moved there from the control page; the main pages no longer ask for the engineer PIN. Recording uses the old recorder: LeRobot's `lerobot-record` set up exactly like `~/so101/record_gui.py`, started as the job `record` through `robot_server/record_runner.py`, which hands LeRobot the page's next / again / stop instead of desktop key presses. Four steps: dataset (new or add to existing, never overwrites; a copy is made before adding), cameras and checks, record, review (counts read back from the dataset) with the old `pack_dataset.sh`. Tested only with the pretend robot (`KIRO_SO101_DIR=tests/fake_so101`); **never recorded on the real robot yet**. E-STOP kills a running recording like teleop (the arms are held, then fold home); the recorder cannot finish the dataset then, so that recording's episodes may be missing. A dataset that was added to keeps its copy from before in `~/.cache/kiro-webapp/dataset_backups`.
>
> **Update 20 Nov, wrist offset.** The silver leader and the black arm have full-circle wrist calibrations (old style); the green arm's is its real range, so the same folded wrist reads -30 deg on the leader and +93 deg on the green arm. The both-arm copy adds the per-arm offsets in `~/.config/kiro-webapp/follow_offsets.json` (now `{"left": {"wrist_flex": 123}}`). Do not recalibrate the black arm or the leader before the demo: the AI skills were trained with their current calibration.
>
> **Update 20 Nov, afternoon.** Left (green) arm calibrated again with every joint moved fully (the 5 Nov file had the elbow range 6 steps wide; the 12 Oct file no longer fitted the elbow, so the motor was probably re-mounted). New ranges match the right arm (shoulder 2380, elbow 2239, gripper 1510); at rest it reads shoulder -103 deg, elbow +97 deg. Old files are kept next to it (`left_follower_before_recalib_*.json`, `backup_2026-11-05/`). The fold pose was taught again (`arm_tuck.py --teach --arm left`). Start the server with `KIRO_LEFT_ARM_OK=1` to use the left arm. Note: `lerobot-calibrate` switches torque on before calibrating; with stale goal registers the arm can move, so the calibration was done with a script that keeps torque off.
>
> **Update 21 Nov, test readiness (branch `claude/robot-test-success-rate-2d4c84`, plus branch `claude/test-readiness` of `~/so101`).** Changes so the two Korean test forms (비상정지 및 오류 복귀, 음성 기반 작업 수행) can be run from the page; the procedure is `docs/TESTING.md`. Web: the server no longer publishes zeros while nobody drives (they fought voice and the robot gamepad); lidar seen then lost for 0.5 s stops everything; odom / lidar rates on the Drive tab; why a program ended (USB lost, killed, error); every job writes `~/so101/logs/web_<job>_<time>.log` with ms times and the bridge's joint angles go to `web_joints_<time>.csv`; a stop meter (System tab, `/api/stops.csv`) measures each stop's time to zero, time to still, distance and creep against the form's limits; bridge ramp 40 deg/s; teleop syncs motor targets before it starts; voice steps switch between 0.5 m / 90 and the test's 0.2 m / 45; a lost link pauses the laptop leader arm and it resumes when control is taken back; Studio repair-top-camera (root helper, `deploy/README.md` 6b, needs sudo), real camera fps, dataset read check after a forced end; the old guard's covered/contact rules are on again when `LIDAR_MASK` exists. Old code: voice judges a whole push-to-talk press (exact phrase only; offline eval: noise moves 67 -> 0, clean recall 64 -> 90%), stop on partial results (0.2-0.5 s after speech), heading hold; guard counts no-reading points in masked directions as the robot; wheel node exits when 12 V goes off and zeroes speed before torque on; gamepad turbo button removed (RB alone drove), top speed 0.2 m/s; `tee -i` in the launcher. All tried only with the pretend robot, ROS domain 77 simulations and synthetic speech: **nothing ran on the real robot.**
>
> **Update 24 Nov, afternoon.** Wrist cameras moved to USB 2.1 (right, black gripper) and 2.4.2 (left, green gripper), checked by picture; `~/so101/config/cameras.json` updated (so101 commit 9b4696d), all three cameras normal. Autonomous skills: Play repeats (Runs, pause between runs). Teleop uses the leader wherever it is plugged in (robot or laptop). Only trained model on the robot: `right_arm_task2_act` (23 Oct); the model trained on 23 Nov was not found on the robot or in the user's Google Drive.
>
> **Update 24 Nov (test day).** Leaders: grey = right-leader board (calibration of 21 Oct, good), yellow = left-leader board, recalibrated 24 Nov 11:2x (the 5 Nov file had a 6-step gripper range; backups kept in the calibration folder). The user swaps them on the table: grey on the right, yellow on the left. Copy mode is back (user's plan: both one-to-one and one leader for both arms): Arms tab "Both arms copy ONE leader (grey)". The server refuses leader calibrations with a few-step range or a 0..4095 shoulder/elbow. Lidar setup not done yet: obstacle stop off. Yellow leader's shoulder (24 Nov, afternoon): the green arm's adapter had sagged to 4.1 V (replaced, 5.1 V now) and the shoulder range was lopsided. Its zero is now shifted so straight up reads 2047 (no wrap-around), drive_mode 0, and `~/.config/kiro-webapp/leader_tune.json` maps it onto the green arm from two measured poses (rest -> -101 deg, up -> 0.3 deg; scale 0.983, offset 0.27), applied by `robot_server/lerobot_patch.py` in teleop (`teleop_runner.py`) and Studio recording. lerobot_patch also honours drive_mode in degrees (LeRobot 0.6.1 ignores it). Laptop leaders and the copy relay do not use the tune.
>
> **Update 23 Nov, evening.** One leader for both arms is gone (user's choice): `follow`, `leader_relay.py`, and the one-leader Studio recording are removed. Leader arms on the laptop: Right, Left or Both (2 leaders); with two plugged in, the page asks to move the right one to tell them apart (the browser cannot see board serials). The right leader drives the right arm and the left leader the left arm, separately or at once (Arms tab: Teleop per arm, Both arms: two teleop programs; Studio: right / left / both with their own leaders). Leaders are named by their serial in `/etc/udev/rules.d/99-so101.rules`, so any USB port works. 7 old `tests/test_studio.py` recording tests fail since the wrist cameras moved USB ports (23 Nov); they pass one by one.
>
> **Update 23 Nov.** The base was turned around: wheel servos are now front-left 9, front-right 10, rear-left 7, rear-right 8 (left side 7 and 9, right side 8 and 10). Changed in `~/so101` (commit c6df292: base node default `ids`, hw_test_wizard, mecanum_test, servo tester); signs per position unchanged. The lidar now points the other way: run the Studio lidar setup again before switching the obstacle stop on. Voice: tap to listen with the phone/laptop microphone (https 8443), drive until "stop" (max 1 m). The server runs as the systemd service `kiro-webapp`.
>
> **Update 21 Nov, night.** Lidar setup in Studio (`robot_server/lidar_setup.py`): with the lidar in its final place, two snapshots (space clear, box 30-60 cm in front) measure the mounting angle and a self mask (per 5 degrees, how far the lidar sees the robot itself). Save writes `~/so101/config/lidar.env` (`LASER_YAW`, `LIDAR_MASK`, `OBSTACLE_STOP=1`, backup kept). The old guard in `~/so101` got a `self_mask` parameter (commit 80fec91 there, read by `run_base_teleop.sh`), and the web map and `guard.py` skip masked points. The wheel program restarts itself when the lidar goes quiet for 5 s with the stop on. Tried only with the pretend lidar: **the obstacle stop is still OFF (`OBSTACLE_STOP=0`) until the user runs the setup on the robot.** Voice steps are 0.5 m / 90 degrees with an English / Korean switch. Train in Colab is merged. The branch `claude/robot-test-success-rate-2d4c84` is unfinished (WIP commit, changes the dead-man in `control.py`) and not merged: it needs the user's OK.
>
> **Update 20 Nov.** The user did not like the lime/lilac look from the 19 Nov evening session, so both pages are back to the neutral black-and-white look (`web/style.css` only; `console.css`, `dashboard.css` and the Geist Mono font were removed). Kept from that session: the server's obstacle stop (`robot_server/guard.py` and its switch on the Drive tab) and the phone top-bar fixes. The dashboard shows 2 x 2 live boxes plus the live server log; a button pauses the camera streams.
>
> **Update 19 Nov, evening (cloud session, could not reach the robot).** New look for both pages (rounded dark tiles, lime and lilac, Geist Mono numbers, all stored offline): `web/dashboard.css`, `web/console.css`. The dashboard was rebuilt (camera block on top, then tiles). The web server got its own obstacle stop (`robot_server/guard.py`, 71 tests pass, tried only with the pretend robot). The phone page now has a visible Dashboard button. Two Claude Code skills were added in `.claude/skills/`. **Not done:** nothing here was run on the real robot; voice still uses the Jetson's microphone, not the phone's; the leader arm still needs a laptop with Chrome or Edge. Sections 4 and 7 below are out of date.

Written by a Claude session that ran in the cloud and could not reach the robot. It is for the next session, which should run **on the Jetson**. Everything here was agreed with the user unless marked "proposed" or "open".

## 1. The goal

| | |
|---|---|
| What | A standalone, wireless robot controlled from one web page |
| Deadline | Demo on **20 Nov 2026** |
| Rules | Works offline. No router. Laptop or phone needs only a browser. One operator at a time. Zero cost |
| User | New owner of the project, beginner in networking. Wants to discuss and decide before building |

## 2. What the cloud session never saw

The newest robot code exists **only on the Jetson**. The cloud session read an 11 October copy from Google Drive and five screenshots taken on 18 November. Treat every statement below about the local app as "from screenshots" until you have read the code.

## 3. Decisions made

| Topic | Decision |
|---|---|
| Network | Jetson creates its own hotspot ("haebotwifi", renamed from GeminiBOT on 20 Nov 2026). Page address `http://10.42.0.1:8080` |
| Tailscale | Not used. Optional later for remote work from home |
| SSH | Only a tool for setup and fixing. Already enabled on the Jetson on 18 Nov |
| Operator device | Browser only. No ROS or Python on the laptop |
| Driving inputs | On-screen sticks, laptop gamepad (hold LB), keyboard (hold Space, W A S D, Q E). All three stay |
| Voice | On-screen hold-to-talk button. English and Korean. Runs on the Jetson, offline |
| Arms for now | Leader arms plugged into the robot by USB. Wireless leader arms later |
| Skills | Trained ACT models run on the Jetson |
| Web page tech | Plain HTML and JavaScript, no build step, no CDN |
| Scope of the web app | **All** functions of the old local app move to the web app, including servo tester and calibration (a developer sits next to the robot) |
| Old code | Reuse its logic. Do not rewrite what already works on the robot |
| Language | The page gets an English / Korean switch |

## 4. State of this repo (version 0.1)

| Part | State |
|---|---|
| Driving page, operator lock with PIN, E-STOP, heartbeat stop | Works in mock mode. 18 automatic tests pass. Checked in a real browser |
| `RosBase`, `deploy/twist_mux.yaml`, `deploy/kiro_base.launch.py`, hotspot script, systemd units | **Written, never run on the robot.** Expect fixes |
| Camera, arm buttons, teleop, skills, voice, health, shutdown | Not built |

The user has seen the mock version and liked the idea.

## 5. The old local app on the Jetson

Window title "SO-101 테스트 통합 UI", a Tkinter program with eight tabs. From screenshots:

| Tab | What it does |
|---|---|
| 팔 제어판 | Teleop (left, right, both, bimanual), calibration, fold / hold / release / save pose |
| 서보 테스터 | Scan servos, change IDs, move one servo |
| 카메라 테스트 | View cameras |
| 데이터 기록 | Record LeRobot datasets. Arm choice (right, left, bimanual). Cameras from `config/cameras.json`: `top` (Gemini 335 colour), `right_wrist`, `left_wrist`. H.264 or AV1 |
| 베이스 조종 | Start the base stack. Gamepad. **Voice driving in Korean** (push-to-talk, fixed steps of 0.2 m and 45°, confidence limit, wake word). **Lidar obstacle guard** (front, left, right, back). Quick-command buttons and typed commands |
| 모드 테스터 | Switch between record mode and drive mode with pre-checks |
| 검증 마법사 | 13-step hardware check with report |
| 노트북 원격 제어 | A laptop controls a follower arm over the network (sends on 5005, receives on 5558, "gemini format"), with ramp, speed and dead-man settings |

Seen in the screenshots:

- Mode tester log shows a crash: `min() iterable argument is empty` (likely when no follower voltage can be read).
- Only 2 of 4 arm boards were connected.
- `right_wrist` and `left_wrist` cameras were not plugged in. `top` was found.

Was it "vibe coded"? It was built with Claude Code and tested on the real robot, with dated measurements in its notes. The logic is worth keeping. It is a developer test tool, not a product screen.

## 6. First jobs for the session on the Jetson

Do these in order. Ask the user before each step that changes something.

| # | Job | Notes |
|---|---|---|
| 1 | Find the old code | Probably `~/so101`. Read its `CLAUDE.md` first |
| 2 | Check it | `git status`, `git remote -v`, size, and search for keys and passwords |
| 3 | Ask the user to make the GitHub repo private | Repo Settings, General, Danger Zone, Change visibility |
| 4 | Back the old code up to GitHub | For example as branch `jetson-legacy` of `haebot-webapp`, or a separate private repo. Set up git login on the Jetson together with the user. No models, datasets, videos or venvs |
| 5 | Bring up version 0.1 on the robot | Follow `deploy/README.md`: mock test over the hotspot, then `twist_mux`, then robot mode with wheels on blocks, then the floor test. Fix what breaks and push the fixes |
| 6 | Map old functions to web modules | For each tab in section 5, find the function or script to reuse |

Creating the hotspot takes over the Wi-Fi card, so the Jetson loses internet. Do the GitHub work first, or use an Ethernet cable.

## 7. UI redesign (agreed direction)

The user finds the current page generic. The agreed direction follows the "Swiss" style from the frontend-design skill at `github.com/Ilm-Alan/frontend-design` (a style guide, read it before designing).

| Aspect | Rule |
|---|---|
| Surface | White or `#F7F7F8`. Thin 1 px lines or a visible grid. No shadows, no rounded card stack |
| Type | One sans-serif family for everything. Left-aligned. Numbers as layout elements. Fonts must be system fonts or bundled in the repo (offline) |
| Colour | One accent (proposed: blue `#002FA7`). **Red is used only for E-STOP** |
| Content | Only real information. No fake numbers, no filler labels, no "coming soon" tiles. An empty panel stays empty |
| Language | English / Korean switch in the top bar. All strings in one dictionary. Choice is remembered |
| Voice | On-screen hold-to-talk button, also Y on the gamepad |
| Safety | E-STOP always visible and large. Big touch targets on phones |

Layout: the camera is the main view. The map is a small inset. The sticks sit over the lower corners of the camera view. A right-hand rail holds Mode, Arms, Skills, Voice and Health.

```
+-----------------------------------------------+------------------+
| HAEBOT ROBOT   Link 12 ms   You are driving   |     [ E-STOP ]   |
+-----------------------------------------------+------------------+
|                                               | Mode             |
|              CAMERA (live)                    | Arms             |
|   [map]                          speed        | Skills           |
|  (move stick)                  (turn stick)   | Voice [hold]     |
|                                               | Health           |
+-----------------------------------------------+------------------+
```

## 8. Features to add, in the agreed order

| # | Feature | How |
|---|---|---|
| 1 | New UI and camera view | Small preview stream from the Jetson. Only one program can open a camera at a time |
| 2 | Arm buttons: fold, hold, release | Reuse the old fold script |
| 3 | Teleop on / off | Start and stop the existing LeRobot teleop command |
| 4 | Health and shutdown | Servo voltage, temperature, current. Shut down and restart buttons |
| 5 | Run a skill | Model `right_arm_task2_act`: ACT, right arm, cameras `top` and `right_wrist` at 640x480, trained 20,000 steps. The 206 MB file is in the project Google Drive, not in git |
| 6 | Voice | Reuse the old voice code and obstacle guard. Add English |
| 7 | Laptop remote arm control | Reuse the old network receiver. A browser version (Web Serial) can come later |
| 8 | Recording, check wizard, servo tester, calibration | After the demo unless the user says otherwise |

Camera conflict to remember: the Orbbec ROS driver and LeRobot cannot open the Gemini 335 at the same time.

## 9. Security (proposed, waiting for the user's answers)

| Layer | Proposal |
|---|---|
| Wi-Fi | Password on the hotspot |
| Roles | Viewer (watch, press E-STOP), Operator (PIN: drive, arms, skills, voice), Engineer (longer password: servo tester, calibration, settings, shutdown) |
| PIN storage | Hashed, in a root-only file on the Jetson. Never in git |
| Sessions | Auto-logout after a few idle minutes |
| Dangerous actions | Hold-to-confirm for release torque, change servo ID, shut down |
| Log | Who took control, every E-STOP, every dangerous action |
| HTTPS | Self-signed certificate. Also lets the microphone work without a browser flag |
| Hardware | A physical switch that cuts servo power |

Open questions: three roles or two? May a viewer watch without logging in? May a viewer press E-STOP (recommended: yes)? HTTPS now or after the demo?

## 10. Other open questions

| Question | Why it matters |
|---|---|
| What exactly must be shown on 20 Nov, and to whom? | Sets the order of work |
| Is voice a must for 20 Nov? | It needs the most testing |
| Is there a physical servo-power switch on the robot? | Needed before public demos |

## 11. Documents

| File | Content |
|---|---|
| `docs/KIRO_Command_Center_Project_Plan.docx` | Full plan with milestones M0 to M5 |
| `docs/ARCHITECTURE.md` | Message formats and ROS topics |
| `deploy/README.md` | Step-by-step robot setup |

## 12. Code review pass (2 Dec 2026, Jetson session)

- Static analysis (ruff) over `robot_server/` and `tests/`: unused imports removed, `raise ... from e` added where errors are re-raised (B904), no logic changes.
- Bug fixed: `camera.find_cameras()` did `import cams_config`, which took whichever `cams_config.py` was first on `sys.path`. The runner modules put the real `~/so101` there at import, so the tests' pretend folder (and any other `so101_dir`) read the real robot's cameras; on a Jetson with no cameras plugged in 14 studio tests failed. Now the file of the given folder is loaded explicitly (`_load_cams_config`), with a regression test in `tests/test_camera.py`. Full suite: 253 passed.
- Browser check of mock mode (`KIRO_PORT=8090 KIRO_HTTPS_PORT=8453 KIRO_BACKEND=mock KIRO_SO101_DIR=tests/fake_so101`): index, dashboard and studio load with no console errors; Take control with the mock PIN works. The live service keeps 8080/8443, so a second copy needs both ports changed.
