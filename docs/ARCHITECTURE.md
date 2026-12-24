# Architecture

![Architecture](img/architecture.png)

## Parts

| Part | File | Job |
|---|---|---|
| Page | `web/app.js` | Reads gamepad, on-screen sticks and keyboard. Picks one. Sends it 20 times per second |
| Server | `robot_server/main.py` | Serves the page and one WebSocket at `/ws` |
| Controller | `robot_server/control.py` | Operator lock, PIN, E-STOP, watchdog, speed limits. No network or ROS inside, so it is easy to test |
| Base | `robot_server/base.py` | `MockBase` (pretend robot) or `RosBase` (real robot through ROS 2) |

## From stick to wheel

```
stick / gamepad / keys
   -> browser, 20 messages per second
   -> WebSocket /ws
   -> Controller: is this the operator? is E-STOP off? is the message fresh?
   -> /cmd_vel_raw                      (ROS 2 topic, same as the robot gamepad and voice)
   -> obstacle_guard                    (old code: lidar stop; pass-through when there is no lidar)
   -> /cmd_vel
   -> mecanum_base_node                 (old code: mecanum math, writes servo speeds, 0.5 s timeout)
   -> 4 wheel servos
```

The server sends speeds only while the operator is active. When driving ends it sends a few zeros and then goes silent, so the gamepad on the robot can drive.

## Robot programs

`robot_server/robot.py` starts the old programs from `~/so101` as child processes (`robot_server/jobs.py`). Each job lists the devices it opens. A second job that wants the same arm port or camera is refused. The camera preview lets go of a camera while a skill uses it and takes it back afterwards.

| Page button | Job | Program | Devices |
|---|---|---|---|
| Start base | `base` | `run_base_teleop.sh --inner` (wheel node, lidar, guard, robot gamepad) | `/dev/so101_base`, `/dev/rplidar` |
| Start the map | `map` | `map_runner.py`: `so101_nav autonav.launch.py drive:=false` and the Orbbec depth driver | `/dev/rplidar`, and `/dev/so101_base` if it is plugged in |
| Teleop on | `teleop_<side>` | `lerobot-teleoperate` | follower and leader ports |
| Fold / Hold / Release | `arm_<side>` | `arm_tuck.py --tuck / --hold / --release --yes` | follower ports |
| Skill Run | `skill` | `run_policy.sh run <model> 20` | right follower, `cam:top`, `cam:right_wrist` |
| Voice start | `voice` | `ros2 run so101_base voice_cmd` (push-to-talk, `lang:=ko` or `en`) | microphone |
| Leader arm on the laptop, Wave | `bridge` | `twin_bridge.py --arms right --listen 127.0.0.1:5558 --allow-from 127.0.0.1 --ramp 90 --deadman 0.5`. The server converts leader readings to angles (LeRobot's maths, leader calibration file) and sends them by UDP | follower port |
| Check wizard step | `wizard` | `wizard_runner.py <step>`: runs `hw_test_wizard.Wizard.t_<step>` from the old code without a screen | per step (see `WIZARD_USES`) |
| Studio: start recording | `record` | `record_runner.py record <settings>`: the old recorder's set-up (`record_gui.ARMS`, `cams_config`, `cam_tune`), then LeRobot's own `lerobot-record`. Next / again / stop arrive on stdin (the old window pressed → ← Esc on the desktop); force stop = Ctrl+C | follower and leader ports, `cam:<key>` of the chosen cameras |
| Studio: package for upload | `pack` | `pack_dataset.sh <user/name>` (tar.gz, checksum, training notes in `~/Desktop/데이터셋_업로드`) | none |

Not jobs (short, one command each, under the servo-probe lock): servo tester commands (`servo_tool.py`, reusing `so101_servo_tester.Bus`) and quick / typed commands (published on `/voice/say` for the old voice node).

Health (`servo_probe.py`) runs every 6 s as a short separate process with a time limit, because the servo SDK can hang on a stuck USB board.

## Live map and depth picture

`so101_nav` (its own ROS package in `~/ros2_ws/src`) builds a 3D map from the lidar and the Gemini depth camera and drives around obstacles. The page's "Start the map" button starts it in its view-only mode (`map_runner.py`, below); driving by itself is started in a terminal with `run_autonav.sh --drive`, never by this server. `robot_server/navmap.py` listens to its topics on the server's own ROS node and `web/navmap.js` draws them in the main view of the control page ("Live map", WebGL2, no library). `http://<robot>:8080/#map` opens the map large.

- The map has its own WebSocket, `/ws/map`. It only sends; whatever a page sends there is ignored. A viewer with a bad link gets fewer pictures and never holds up the 20 Hz control loop on `/ws`.
- The map topics are received only while somebody looks. Always received: `/surround/status` and `/drive_gate/status` (one or two short lines per second), which tell the page that `so101_nav` runs (`nav` in the `state` message).
- `so101_nav` has the wheel board while it runs. So the server refuses to start the base (or a wheel step of the check wizard), and its servo check every 6 s leaves that board alone, also in the seconds before `so101_nav` talks.
- E-STOP reaches it through `/e_stop`: its drive gate sends speed 0 and forgets the goal, the program stays on. The server then watches the measured speed (`/odom`). Only if a wheel still turns after 1.5 s, or no speed comes in, `wheel_stop.py` switches the wheels off as after a normal base stop.

- The depth picture is `GET /camera/depth.mjpg` (640 wide, 8 fps): red 0.3 m, blue 4 m, black not measured, with the distance in the middle and to the nearest thing. It shows the driver's `/camera/depth/image_raw`, whoever started the driver. `depth` in the `state` message tells that the camera sends.

`map_runner.py` starts the programs and looks after them:

- `drive:=false`: the autonomous driving cannot turn a wheel, whatever goal comes. With the wheel board plugged in, the wheel program of `so101_nav` runs and the person drives with the sticks. Without it, or when the wheels do not answer (12 V off), it sends "the robot stands still" (`/odom` and its transform), because the map needs a place for the robot.
- Depth driver: 848x480 at 15 fps on USB 3, 10 fps on USB 2. When no picture comes, the page's colour picture is paused (both can be too much for one USB 2 connection), then smaller pictures are tried. A camera that is re-plugged or hangs is started again.
- No lidar scan for 15 s: `so101_nav` is started again, twice at most, then the map ends with the reason on the page.

| `t` on `/ws/map` | Fields | How often |
|---|---|---|
| `info` | `on`, `ready`, `mode`, `blocked`, `lidar_hz`, `depth_hz`, `robot` (size in m), `laser` | when something changes |
| `pose` | `x`, `y`, `th` on the map | 10 per second |
| `grid` | `w`, `h`, `res`, `x0`, `y0`, `cells`: runs of `u` unknown, `f` free, `t` taken, each with a count in base 36 | 2 per second |
| `vox` | `n`, `cols`: base64, 8 bytes per column (cell x, cell y as int16, 25 layers of 5 cm as bits) | 2 per second |
| `path` | `xy` in cm, last point = goal, `th` | when it changes |
| `front` | `xy` in cm: what the lidar sees now | 5 per second |
| `beat` | | when nothing changed for 1 s |

## Messages on the WebSocket

All messages are JSON with a field `t`.

**Page to server**

| `t` | Fields | Meaning |
|---|---|---|
| `drive` | `x`, `y`, `z` (-1 to 1), `en`, `turbo`, `src` | Speed wish. `en` = dead-man held. Also the heartbeat |
| `take` | `pin`, `force` | Become the operator |
| `release` | | Give up control |
| `estop` | `on` | Anyone may send `true`. Only the operator may send `false` |
| `ping` | `ts` | Measures the link delay |
| `base` | `on` | Start or stop the wheel stack (operator) |
| `map` | `on` | Start or stop lidar, depth camera and live map (operator) |
| `teleop` | `side` (`right`, `left`, `both`), `on` | Leader to follower (operator) |
| `arm` | `side`, `action` (`fold`, `hold`, `release`) | Arm pose (operator) |
| `skill` | `name`, `on` | Run or stop a trained model (operator) |
| `voice` | `on` | Start or stop the voice node (operator) |
| `talk` | `on` | Hold-to-talk. Publishes `/voice/listen` (operator) |
| `system` | `action` (`shutdown`, `reboot`) | Jetson power (operator) |
| `leader` | `on`, `side` | Start or stop the arm bridge for the leader arm on the laptop (operator) |
| `leader_pos` | `side`, `raw` (6 servo positions 0-4095) | Leader arm readings, about 30 per second (operator) |
| `wave` | `side` | Small wave from the current pose (operator) |
| `say` | `text` | Quick or typed command for the voice node (operator) |
| `engineer` | `pin` or `lock` | Unlock / lock the engineer tools, the Studio page (operator) |
| `studio` | `cmd`: `hello`, `check` + `settings`, `start` + `settings`, `next` / `redo` (+ `ep`, `phase` the page saw), `stop`, `kill`, `pack` + `repo` | Recording datasets (engineer). A command for an episode or phase that is already over is ignored |
| `guard_profile` | `profile` (`close`, `safe`) | Lidar guard distance used the next time the base starts (engineer) |
| `servo` | `cmd` (`scan`, `torque`, `move`, `setid`), `port`, `id`, `value`, `lo`, `hi`, `arm_ok` | Servo tester (engineer) |
| `wizard` | `step`, `on`, `seconds` | Run or stop one check step (engineer) |
| `wizard_decide` | `step`, `status` (`pass`, `fail`, `skip`) | Person's verdict (engineer) |

**Server to page**

| `t` | Fields | Meaning |
|---|---|---|
| `state` | `you`, `operator`, `estop`, `link_ok`, `need_neutral`, `src`, `cmd`, `odom`, `backend`, `clients` | Sent 10 times per second |
| `robot` | `jobs`, `health`, `cams`, `models`, `voice`, `events`, `left_arm_ok`, `lidar` | Once per second. Health, voice, events and stops are empty until the connection is signed in |
| `wizard_steps` | `steps` | The 13 steps of the old wizard, sent after unlocking |
| `studio` | `session`, `datasets`, `check`, `pack`, `cams`, `ports`, `servo_scan`, `wizard`, `guard_profile`, `info`, `token`, `now` | Once per second and after each Studio command, **only to the unlocked engineer**. The page uses the session cookie for downloads and camera previews. `token` is accepted only as the `X-Studio-Token` header, never in the URL |
| `confirm` | `action`, `ok`, `token` | One-use token for shutdown, reboot, torque release and a servo ID change |
| `scan` | `xy` (flat list of x, y in cm, robot frame), `src` (`lidar` or `mock`) | 5 times per second, only while a scan is fresh |
| `note` | `ok`, `msg`, `about` | Answer to a request |
| `pong` | `ts` | Answer to `ping` |

Axes: `x` forward, `y` left, `z` turning left. The same directions ROS uses.

## ROS 2 topics

| Topic | Type | Who publishes |
|---|---|---|
| `/cmd_vel_raw` | `geometry_msgs/Twist` | Robot server, robot gamepad (`teleop_twist_joy`), voice node |
| `/cmd_vel` | `geometry_msgs/Twist` | `obstacle_guard` |
| `/odom` | `nav_msgs/Odometry` | `mecanum_base_node`, read by the server for the map |
| `/e_stop` | `std_msgs/Bool` | Robot server, 5 times per second (nobody reads it yet) |
| `/voice/listen`, `/voice/say` | `std_msgs/String` | Robot server (hold-to-talk, stop word on E-STOP) |
| `/voice/text`, `/voice/status`, `/obstacle_guard/status` | `std_msgs/String` | Old nodes, shown on the page |

## Pages

| Page | Job |
|---|---|
| `/` | Control: drive, arms, skills, voice, health |
| `/dashboard.html` | Read-only stats for a big screen. Charts keep the last 2 minutes in the browser |

The server answers on HTTPS only (port 8080, self-made certificate unless `KIRO_TLS_CERT` and `KIRO_TLS_KEY` are set). The browser warns once. Web Serial (leader arm) and the microphone use that same address.

## Camera

`GET /camera/<key>.mjpg` streams 480x360 JPEG at 10 fps (about 2 Mbit/s) to a signed-in browser; `depth` is the depth picture (see "Live map and depth picture"). Devices come from the old `cams_config.load()`. A camera is open only while someone watches.
