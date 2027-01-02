# HTX Goaway

ROS2 Jazzy workspace for the HTX Goaway System — a Unitree Go2 quadruped, equipped with an in-house locomotion stack, able to perform perceptive locomotion, flips and upright walk!

## Repository Structure

```
src/
├── goaway_master/               # Top-level launch files (operation, bringup, mapping, localization, navigation, sim2sim)
├── goaway_locomotion/           # In-house locomotion: FSM + RL policies (unitree_sdk2) and the height map for perceptive walking (see note below)
├── goaway_quadruped_controller/ # Go2 ROS front end: cmd_vel mux, status, Unitree / HTX locomotion switching
├── goaway_odometry/             # One odom frame across Unitree and HTX locomotion (Unitree odom / legs / FAST_LIO)
├── goaway_description/          # Go2 URDF and meshes
├── goaway_mapping/
│   ├── mapping_utils/           # L1 cloud merging/accumulation for FAST_LIO and 2D scans
│   └── FAST_LIO/                # FAST_LIO (submodule, goaway branch)
├── goaway_navigation/
│   ├── goaway_yasmin/           # Navigation state machine (YASMIN)
│   ├── localization_manager/    # Gatekeeper for nav2 map loading and AMCL relocalization
│   ├── navplan_processor/       # Validates operator navigation plans
│   ├── goaway_docking/          # Short, exact moves (fixed docking)
│   └── navigation2/             # nav2 (submodule, htxgrrt branch)
├── goaway_camera/               # The Go2's front camera as CompressedImage, and live pictures for the C2
├── htxgrrt_robot_agent/         # The link to C2, and the mission executor (mission_core/ is a copy from htxgrrt_c2)
├── robot_payload/               # What the robot carries: one package per payload
│   └── va_manager/              # Asks the video analytics container over HTTP while a mission has it on
├── goaway_mock/                 # Stand-ins for simulation and testing (goaway_sim, va_mock)
├── htxgrrt_msgs/                # Shared HTX GRRT messages and services (submodule)
└── utils/
    ├── livox_ros_driver2/       # Livox LiDAR driver (submodule)
    ├── unitree_api/             # Unitree ROS2 API messages
    └── unitree_go/              # Unitree Go2 ROS2 messages
app/
├── goaway_ws/                   # Runtime deploy config for the core ROS2 container: compose, entrypoint, custom.env, supervisor conf, reboot manager
├── va_mock/                     # Stand-in for the video analytics container (compose)
├── goaway_ui/                   # React + Vite web UI + Express backend (docker container)
├── goaway_llm/                  # The dashboard chat's instructions, guides and allowed skills
└── goaway_lichtblick/           # Lichtblick mcap/rosbag viewer container config (Caddyfile, layouts)
devops/
├── goway_ws.Dockerfile          # Build/runtime image for the core ROS2 workspace
├── goaway_ui.Dockerfile         # Build/serve image for the web UI
└── goaway_ws-devops-compose.yaml # Dev-machine build container (colcon build inside)
```

> **Locomotion policies:** the RL policies (walking, flips, upright walk, recovery, etc.) are trained and tested in a separate repo, [unitree_rl_mjlab](https://github.com/PiusLim373/unitree_rl_mjlab.git). Only the exported weights are copied here, into `src/goaway_locomotion/config/policy/`, for deployment on the actual robot.

## Setup

Clone the repository and pull in its submodules:

```bash
git clone git@github.com:PiusLim373/goaway_ws.git
cd goaway_ws
git submodule update --init --recursive
```

The submodules cover FAST_LIO, the `htxgrrt` branch of navigation2, `htxgrrt_msgs` and the Livox driver — the workspace will not build without them.

Then export `GOAWAY_WS_PATH` pointing at your checkout of this workspace:

```bash
export GOAWAY_WS_PATH='/abs/path/to/goaway_ws'
```

Add it to your `~/.bashrc` to make it permanent.

This is required — `devops/goaway_ws-devops-compose.yaml` reads it to decide what to bind-mount into the build container, and `docker compose` will refuse to start without it. The commands below use it too.

## Build

Each folder in `app/` is a separate docker project. The prod machine (Unitree Go2 PC) is **arm64**, so the images are arm64 too. On an x86 dev machine, register the QEMU emulators first (run it again if you hit `exec /bin/bash: exec format error`):

```bash
docker run --privileged --rm tonistiigi/binfmt --install arm64
```

The images are public on the GitHub Container Registry, so no login is needed to pull them.

#### goaway_ws (Core ROS2 Program)

Docker image: `ghcr.io/piuslim373/goaway_image:<VERSION>`, e.g. `0.1.2`. Used both to compile this repo and as the running environment on the robot, so both sides share the same env.

```bash
docker pull ghcr.io/piuslim373/goaway_image:<VERSION>
```

Compile the source code inside the build container with the `build_all` alias:

```bash
docker compose -f $GOAWAY_WS_PATH/devops/goaway_ws-devops-compose.yaml up -d
docker exec -it goaway_build /bin/bash
build_all
```

This produces the `install/` folder. Build successful — proceed to the [Deploy](#deploy) section below.

#### goaway_ui (The UI)

Docker image: `ghcr.io/piuslim373/goaway_ui_image:<VERSION>`, e.g. `0.1.2`. Serves the React web app on the robot.

```bash
docker pull ghcr.io/piuslim373/goaway_ui_image:<VERSION>
```

Compile the webapp from source (needs [Node.js 22](https://nodejs.org/en/download)):

```bash
cd $GOAWAY_WS_PATH/app/goaway_ui
npm install
npm run build
```

This produces the `dist/` folder. Build successful — proceed to the [Deploy](#deploy) section below.

## Deploy

Robot: Unitree Go2 PC (arm64), `htxgrrt@192.168.123.161` — username `htxgrrt`, password `Unitree0408`.

<details>
<summary><b>Incremental Updates</b></summary>

**goaway_ws (Core ROS2 Program)** — after `install/` is built on the dev machine, rsync it to the robot:

```bash
rsync -avz --delete $GOAWAY_WS_PATH/install/ htxgrrt@192.168.123.161:/home/htxgrrt/.htxgrrt/app/goaway_ws/install/
```

**goaway_ui (the UI)** — after `dist/` is built on the dev machine, rsync it to the robot:

```bash
cd $GOAWAY_WS_PATH/app/goaway_ui
rsync -avz --delete dist server ui_backend.js htxgrrt@192.168.123.161:/home/htxgrrt/.htxgrrt/app/goaway_ui/
rsync -avz --delete ../goaway_llm htxgrrt@192.168.123.161:/home/htxgrrt/.htxgrrt/app/
```

**Chat (from 2027-01-02)** — `ui_backend.js` now needs the `server/` folder, so the first time also copy `goaway_ui-compose.yaml` and recreate the container. With the old compose file the web server doesn't start:

```bash
scp goaway_ui-compose.yaml htxgrrt@192.168.123.161:/home/htxgrrt/.htxgrrt/app/goaway_ui/
ssh htxgrrt@192.168.123.161 'sudo supervisorctl restart quadruped:goaway_ui'
```

The chat's LLM answers at the robot's own `127.0.0.1:11434`, through an SSH tunnel kept open on the PC that reaches the LLM: `ssh -N -R 127.0.0.1:11434:127.0.0.1:11434 htxgrrt@192.168.123.161`. Without it only the chat is off.

**goaway_lichtblick** — after changing the Caddyfile or layouts:

```bash
rsync -avz --delete $GOAWAY_WS_PATH/app/goaway_lichtblick/ htxgrrt@192.168.123.161:/home/htxgrrt/.htxgrrt/app/goaway_lichtblick/
```

**goaway_reboot_manager** — the rsyncs above don't cover the host-side reboot manager, so copy it on its own whenever it changes:

```bash
scp $GOAWAY_WS_PATH/app/goaway_ws/reboot_manager.py htxgrrt@192.168.123.161:/home/htxgrrt/.htxgrrt/app/goaway_ws/
ssh htxgrrt@192.168.123.161 'sudo supervisorctl restart quadruped:goaway_reboot_manager'
```

**Missions (from 2026-12-25)** — the mission executor keeps C2's missions and their photos in a new folder. Create it before starting the new container, or docker creates it as root and every mission is refused; then copy the compose file and `bootup.env` (keep the robot's own `ROBOT_ID` and `C2_*` lines):

```bash
ssh htxgrrt@192.168.123.161 mkdir -p /home/htxgrrt/.htxgrrt/missions
```

**Front camera (from 2026-12-29)** — `goaway_camera` starts with `goaway_run` and needs goaway_image 0.1.4 or newer (PyAV), so update the image first. It publishes `/front_cam/compressed` (720p, up to 10 fps) and serves the C2's live view through goaway_ui's backend, only while someone watches. Set in the robot's `bootup.env`, then recreate `goaway_run`:

```bash
C2_CAMERAS=front=/front_cam/compressed
CAMERA_FPS=10
CAMERA_JPEG_QUALITY=50
```

**Stand-in video analytics** — until the real container exists, a page with Intrusion and Fire buttons on port 8090. It runs in its own container under supervisor, next to `goaway_run`; `VA_URL` in `bootup.env` says where the robot looks for it. It doesn't start on bootup, because it keeps the front camera streaming and its page has no login:

```bash
# inside robot PC
sudo supervisorctl start quadruped:va_mock
sudo supervisorctl stop quadruped:va_mock
```

To add it to a robot that is already set up, copy `app/va_mock/` and `goaway_supervisor.conf` over, then load the new config. **Lie the robot down first**: the group changed, so `update` restarts all of it, `goaway_run` included:

```bash
scp -r $GOAWAY_WS_PATH/app/va_mock htxgrrt@192.168.123.161:/home/htxgrrt/.htxgrrt/app/
scp $GOAWAY_WS_PATH/app/goaway_ws/goaway_supervisor.conf htxgrrt@192.168.123.161:/home/htxgrrt/.htxgrrt/app/goaway_ws/
ssh -t htxgrrt@192.168.123.161 'sudo supervisorctl update'
```

**New image version** — pull it on the robot, then copy over the compose files that reference the new tag:

```bash
# inside robot PC
docker pull ghcr.io/piuslim373/goaway_image:<VERSION>
docker pull ghcr.io/piuslim373/goaway_ui_image:<VERSION>
```

</details>

<details>
<summary><b>First Deployment (Fresh Robot — No images or no `~/.htxgrrt/` yet)</b></summary>

Pull the images on the robot:

```bash
# inside robot PC
docker pull ghcr.io/piuslim373/goaway_image:<VERSION>
docker pull ghcr.io/piuslim373/goaway_ui_image:<VERSION>
docker pull ghcr.io/piuslim373/lichtblick:1.30.0-arm64
```

Populate `~/.htxgrrt/app/` (copy of this repo's `app/` folder):

```bash
ssh htxgrrt@192.168.123.161 mkdir -p /home/htxgrrt/.htxgrrt/
scp -r $GOAWAY_WS_PATH/app htxgrrt@192.168.123.161:/home/htxgrrt/.htxgrrt/
```

Create the data folders the containers mount:

```bash
ssh htxgrrt@192.168.123.161 mkdir -p /home/htxgrrt/.htxgrrt/{logs,etc,bags,maps,missions}
```

Install Flask, which `reboot_manager.py` needs. It runs on the host under supervisor with the system `python3` (not in a venv and not in a container), and Ubuntu marks that interpreter externally-managed, so use the distro package rather than `pip`:

```bash
# inside robot PC
sudo apt install -y python3-flask
```

Set up supervisor (auto-launches/manages the containers on bootup and during runtime):

```bash
# inside robot PC
sudo ln -s /home/htxgrrt/.htxgrrt/app/goaway_ws/goaway_supervisor.conf /etc/supervisor/conf.d/goaway_supervisor.conf
sudo supervisorctl reread
sudo supervisorctl reload
```

With the folder structure and supervisor config in place, the software binaries can now be deployed into these folders — see [Incremental Updates](#incremental-updates) above.

</details>

## Launching

With supervisor set up, the system starts itself on bootup. 4 programs start under the `quadruped` supervisor group: `goaway_ws`, `goaway_ui`, `goaway_lichtblick` and `goaway_reboot_manager`. A fifth, `va_mock` (stand-in video analytics), is only started by hand.

- Web UI: [http://192.168.123.161:3001](http://192.168.123.161:3001)

Useful commands:

```bash
sudo supervisorctl status                     # check status of all tasks
sudo supervisorctl stop quadruped:goaway_ws   # stop the main ros2 container
sudo supervisorctl start quadruped:goaway_ui  # start the webapp
sudo supervisorctl start quadruped:va_mock    # start the stand-in video analytics (testing only)
```

## Docking

`goaway_docking` moves the robot by a short, exact offset from where it stands. The robot must be unpaused and walking, with no route or mission open.

```bash
# 1 m forward, then 20 degrees to the right
ros2 service call /docking htxgrrt_msgs/srv/DockingTrigger "{offset_x: 1.0, offset_yaw: -20.0}"
ros2 service call /cancel_docking std_srvs/srv/Trigger
```

- `offset_x` is in m, front only. `offset_y` is in m, + left. `offset_yaw` is in degrees, + counterclockwise. The robot moves first, then turns.
- `speed` is `low`, `mid` (default) or `high`.
- `safety` is on by default: the robot stops for an obstacle, waits, and gives up if it stays. With it off, nothing is checked.
- The reply has a docking id. Follow it in `/robot_main_status` (`current_docking_id`, `current_docking_status`), or in `/docking_status` with the reason when it fails.
- Pausing the robot ends the docking. New routes are refused while one runs.
- The lidar can't see low objects or things right beside the robot: check the side before a sideways docking.

Limits, speeds and tolerances are in `src/goaway_master/config/goaway_docking.yaml`.
