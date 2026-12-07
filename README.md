# L.A.D — Learn Autonomous Driving

![version](https://img.shields.io/badge/version-1.0.0-blue)
![license](https://img.shields.io/badge/license-Apache--2.0-green)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble-orange)

L.A.D is a web platform for learning and researching robotics and autonomous driving.
Students open a browser and get a ROS 2 environment: a visual block editor that
generates ROS 2 nodes, a code editor, a terminal inside a ROS 2 container, and a 3D
simulator of a 1:10 scale car. No installation is needed on the student's computer.

The same workspace can also drive a physical [Quanser QCar 2](https://www.quanser.com/products/qcar-2/):
the simulator becomes a digital twin.

[![The driving stack running in the simulator](docs/videos/thumbs/05_driving_stack.jpg)](docs/videos/05_driving_stack.mp4)

## Contents

- [L.A.D](#lad)
- [Requirements](#requirements)
- [Install](#install)
- [Run](#run)
- [First steps](#first-steps)
- [Demo videos](#demo-videos)
- [Configuration](#configuration)
- [Physical QCar](#physical-qcar)
- [Architecture](#architecture)
- [Deploying for a class or online](#deploying-for-a-class-or-online)
- [Development](#development)
- [Troubleshooting](#troubleshooting)
- [Versions](#versions)
- [Third-party material](#third-party-material)
- [License](#license)

## L.A.D

**For students**

- A course of 12 units (in development), from an introduction to ROS 2 up to planning,
  control and safety: Introduction, Vehicle Dynamics, ROS 2 Concepts, Sensing, ROS 2
  Advanced, Transformations, Perception, Simulation, Planning, Control, AI, Safety V&V.
- Progress tracking per level and per objective.
- An in-browser IDE, with three views of the same workspace:
  - **Code**: a node canvas where each node becomes a ROS 2 node (publisher, subscriber,
    controller, launch file, URDF, TF frame…), next to a text editor for the generated
    Python (C++ in development).
  - **Simulation**: a 3D scene with the QCar 2, LIDAR, cameras, traffic lights,
    pedestrians and other cars. It is driven by `/cmd_vel` and publishes `/odom`, `/scan`
    and camera images.
  - **Terminal**: a bash session in the ROS 2 container (`ros2 run`, `ros2 topic echo`,
    `colcon build`…).

**For teaching and research**

- A modular driving stack built from nodes: Lanelet2 map and routing, route tracker,
  steering controller (pure pursuit, Stanley, PID), speed reference and speed controller,
  vehicle interface with safety stops (more controllers in development).
- Simple map editor (drag and drop) that converts custom maps to the Lanelet2 map format.
- Nav2 navigation on Lanelet2 maps (Smac Hybrid-A* planner, Regulated Pure Pursuit).
- **Equation Law**: write a control law as equations, without code.
- Experiment tools: controller A/B bench, parameter sweep, trial archive, live ROS graph,
  graph validation, two-way sync between the generated Python and the blocks.
- Physical QCar 2 support: file editing and terminal on the car, live telemetry, and a
  digital twin in the simulator.

## Requirements

| Software | Version | Notes |
|---|---|---|
| Docker | Docker Desktop, or Docker Engine with the Compose plugin | Runs the ROS 2 container. The image uses several GB of disk. |
| Python | 3.10 or newer | Backend (Django). On Ubuntu/Debian also install `python3-venv`. |
| Node.js | 18 or newer | Frontend (React). |
| Git | any recent version | |

Installers are provided for Linux/macOS and for Windows 10/11. One computer can host a
small class on its local network (see [capacity](#deploying-for-a-class-or-online)).

## Install

Clone the repository and run the installer from the root folder.

**Linux / macOS**

```bash
git clone https://github.com/NicomedesPommier/L.A.D.git
cd L.A.D
chmod +x installer.sh scripts/*.sh
./installer.sh
```

**Windows**

```bat
git clone https://github.com/NicomedesPommier/L.A.D.git
cd L.A.D
installer.bat
```

The installer:

1. checks the requirements;
2. creates the Python environment and installs the backend dependencies;
3. installs the frontend dependencies;
4. creates the database and loads the course;
5. asks for an administrator account;
6. builds the ROS 2 Docker image (10 to 20 minutes the first time).

The IP of the host is autodetected. No IP configuration is required.

<details>
<summary>Manual installation</summary>

```bash
# 1. Network config file (the IP is filled in by the start script)
cp config/ip_config.example.json config/ip_config.json

# 2. Backend
cd LAD/lad
python3 -m venv ../.venv
source ../.venv/bin/activate          # Windows: ..\.venv\Scripts\activate
pip install -r requirements.txt
python manage.py migrate
python manage.py load_curriculum
python manage.py createsuperuser
cd ../..

# 3. Frontend
cd AVEDU/avedu && npm install && cd ../..

# 4. ROS 2 container
cd qcar_docker && docker compose build && cd ..
```

</details>

## Run

**Linux / macOS**

```bash
./scripts/start-all.sh      # start all services
./scripts/stop-all.sh       # stop all services
```

**Windows**

```bat
scripts\start-all.bat
scripts\stop-all.bat
```

Open **http://localhost:3000**. Other computers on the same network use
`http://<host IP>:3000`. The start script prints this address.

The start script autodetects the host IP, starts the ROS 2 container, applies the
database migrations, and starts the backend and the frontend.

<details>
<summary>Starting each service manually</summary>

```bash
# ROS 2 container
cd qcar_docker && docker compose up -d

# Backend (from LAD/lad, with the virtual environment active)
python manage.py runserver 0.0.0.0:8000

# Frontend (from AVEDU/avedu)
npm start
```

</details>

## First steps

1. Open http://localhost:3000 and sign in with the administrator account, or register a
   new account with *Create account* on the home page.
2. **Learn** (`/learn`) contains the course. Select a unit, then a level.
3. **Research** (`/research`) is the free IDE. Create a workspace, then:
   - drag blocks from the palette and connect them;
   - connect a block to **Convert to Code** to generate its ROS 2 node, and press Run;
   - open the **Simulation** tab for the car and the **Terminal** tab for a shell.
4. The Django admin is at http://localhost:8000/admin (course content, users, workspaces).

The [demo videos](#demo-videos) show each of these steps.

## Demo videos

Each video shows one example recorded on the platform. Click a thumbnail to open the video.

| | | |
|:---:|:---:|:---:|
| [![1](docs/videos/thumbs/01_workspace_and_package.jpg)](docs/videos/01_workspace_and_package.mp4)<br>**1 · Workspace and package**<br>Create a workspace and a ROS 2 package | [![2](docs/videos/thumbs/02_publisher_subscriber.jpg)](docs/videos/02_publisher_subscriber.mp4)<br>**2 · Publisher and subscriber**<br>Two nodes that communicate over a topic | [![3](docs/videos/thumbs/03_urdf_car.jpg)](docs/videos/03_urdf_car.mp4)<br>**3 · A car in URDF**<br>Links, joints and visuals, with a 3D preview |
| [![4](docs/videos/thumbs/04_simulation.jpg)](docs/videos/04_simulation.mp4)<br>**4 · Simulation**<br>Drive the simulated car with LIDAR and cameras | [![5](docs/videos/thumbs/05_driving_stack.jpg)](docs/videos/05_driving_stack.mp4)<br>**5 · Driving stack**<br>Map, tracker and controllers started from one launch file | [![6](docs/videos/thumbs/06_urdf_car_tf.jpg)](docs/videos/06_urdf_car_tf.mp4)<br>**6 · URDF and TF**<br>Frames and transforms for the car |
| [![7](docs/videos/thumbs/07_live_tuning.jpg)](docs/videos/07_live_tuning.mp4)<br>**7 · Live tuning**<br>Change parameters while the car drives | [![8](docs/videos/thumbs/08_rosbag.jpg)](docs/videos/08_rosbag.mp4)<br>**8 · Rosbag**<br>Record and replay a drive | [![9](docs/videos/thumbs/09_equation_law.jpg)](docs/videos/09_equation_law.mp4)<br>**9 · Equation Law**<br>A control law written as equations |
| [![10](docs/videos/thumbs/10_build_your_own_map.jpg)](docs/videos/10_build_your_own_map.mp4)<br>**10 · Build your own map**<br>Draw a map, convert it to Lanelet2 and drive on it | [![11](docs/videos/thumbs/11_obstacle_stop.jpg)](docs/videos/11_obstacle_stop.mp4)<br>**11 · Obstacle stop**<br>Stop for an obstacle detected by the LIDAR | [![12](docs/videos/thumbs/12_traffic_rules.jpg)](docs/videos/12_traffic_rules.mp4)<br>**12 · Traffic rules**<br>Traffic lights and stop signs on the route |
| [![13](docs/videos/thumbs/13_nav2_navigate_to_pose.jpg)](docs/videos/13_nav2_navigate_to_pose.mp4)<br>**13 · Nav2**<br>Nav2 plans a route along the lanes and drives to a goal | | |

### Physical QCar 2 tests

Test drives of a physical QCar 2 on the SDCS floor mat, controlled from L.A.D. The videos
have no audio.

| | | | | | |
|:---:|:---:|:---:|:---:|:---:|:---:|
| <a href="docs/videos/qcar_01_straight.mp4"><img src="docs/videos/thumbs/qcar_01_straight.jpg" width="130" alt="QCar 1"></a><br>**1 · Straight**<br>Straight section of the mat | <a href="docs/videos/qcar_02_curve.mp4"><img src="docs/videos/thumbs/qcar_02_curve.jpg" width="130" alt="QCar 2"></a><br>**2 · Curve**<br>Drive through a curve | <a href="docs/videos/qcar_03_curve_close.mp4"><img src="docs/videos/thumbs/qcar_03_curve_close.jpg" width="130" alt="QCar 3"></a><br>**3 · Curve, close view**<br>The car next to the centre line | <a href="docs/videos/qcar_04_overview_360_view.mp4"><img src="docs/videos/thumbs/qcar_04_overview_360_view.jpg" width="130" alt="QCar 4"></a><br>**4 · Overview and 360° view**<br>The mat, then the live 360° view in the IDE | <a href="docs/videos/qcar_05_digital_twin.mp4"><img src="docs/videos/thumbs/qcar_05_digital_twin.jpg" width="130" alt="QCar 5"></a><br>**5 · Digital twin**<br>The digital twin in the IDE next to the car | <a href="docs/videos/qcar_06_restart_on_road.mp4"><img src="docs/videos/thumbs/qcar_06_restart_on_road.jpg" width="130" alt="QCar 6"></a><br>**6 · Restart on the road**<br>The car is placed back on the road and continues |

## Configuration

### Network

The IP of the host is autodetected and stored in `config/ip_config.json`. The installer
creates the file and the start script updates it on every start. The file is not tracked
by git.

```json
{
  "exposed_ip": "192.168.1.100",
  "frontend_port": 3000,
  "backend_port": 8000,
  "rosbridge_port": 9090,
  "scheme_http": "http",
  "scheme_ws": "ws"
}
```

To set the IP manually, run `node scripts/set-ip.js <IP>` or set the `EXPOSED_IP`
environment variable. The environment variable has priority over the file.

### Backend settings

By default the backend runs in development mode, intended for a trusted local network.
For any other case, copy `LAD/lad/.env.example` to `LAD/lad/.env` and edit it. Main
settings:

| Variable | Default | Meaning |
|---|---|---|
| `DJANGO_DEBUG` | `true` | Set to `false` for any deployment outside a trusted network. |
| `DJANGO_SECRET_KEY` | development key | Required when `DJANGO_DEBUG=false`. |
| `DJANGO_ALLOWED_HOSTS` | `*` | Exact host names when `DJANGO_DEBUG=false`. |
| `REGISTRATION_INVITE_CODE` | empty | When set, registration requires this code. |
| `MAX_CONCURRENT_TERMINALS` | `10` | Maximum number of terminals open at the same time. |
| `QCAR_WORKSPACES` | `all` | Who may create QCar workspaces: `all`, `staff` or `off`. |
| `DATABASE_URL` | SQLite | A `postgresql://` URL switches the database to Postgres. |

### ROS 2 container

Features are enabled with environment variables in `qcar_docker/docker-compose.yml`:
`BROWSER_SIM`, `ENABLE_ROSAPI`, `ENABLE_JSP`, `ENABLE_WVS`, `ENABLE_GAZEBO`,
`ENABLE_TURTLESIM`, `ENABLE_DUMMY_CAMERAS`. The default is the browser simulator
(`BROWSER_SIM=1`), which does not use Gazebo. Keep `ENABLE_GAZEBO=0` with it.

## Physical QCar

L.A.D can work with a physical QCar 2 on the same network as the host.

1. **Prepare the car (once).** From the host, with the backend's Python environment
   active:

   ```bash
   python scripts/deploy_qcar_onboard.py --host <QCar IP>
   ```

   The script asks for the car's SSH password, uploads `qcar_docker/qcar_onboard`, builds
   the `lad_qcar` container on the car and starts it. Quanser's drivers stay on the car's
   host system. L.A.D code runs in the container.

2. **Create a QCar workspace.** In **Research**, press *Create Canvas*, enable
   **Connect to a physical QCar**, and enter the car's **IP address**, **SSH user** and
   **SSH password**. These values are saved with that workspace only. The password is
   stored encrypted and is not returned to the browser.

3. **Work on the car.** In a QCar workspace the file explorer and the terminal run on the
   car, the **Viz** tab shows live telemetry and cameras, and the **Simulation** tab is
   the digital twin of the car.

If the car's IP changes, click the **QCAR** badge on the workspace card and edit it.

Full guide, including calibration: [docs/PHYSICAL_QCAR.md](docs/PHYSICAL_QCAR.md).

## Architecture

```
Browser ── React frontend :3000 ──► Django backend :8000 ──► ROS 2 container
   │                                   REST API, accounts,      rosbridge :9090
   │                                   WebSocket terminal       static files :7000
   └────────────── rosbridge WebSocket :9090 ─────────────────► ROS 2 Humble, Nav2, Lanelet2
```

| Service | Port | Purpose |
|---|---|---|
| Frontend (React) | 3000 | Web interface |
| Backend (Django, Daphne) | 8000 | REST API, admin, WebSocket terminal |
| rosbridge | 9090 | ROS topics for the browser |
| Static files | 7000 | URDF and meshes |
| web_video_server | 8080 | Camera streams (off by default) |

Each workspace has its own ROS namespace (`/ws_<workspace id>`), so several students can
share one container. The simulator runs in the student's browser. The server relays the
ROS messages.

```
L.A.D/
├── AVEDU/avedu/       React frontend (IDE, blocks, simulator, lessons)
├── LAD/lad/           Django backend (accounts, course, workspaces, terminal)
├── qcar_docker/       ROS 2 container: packages, maps, launch files
│   └── qcar_onboard/  Container that runs on a physical QCar
├── config/            Network configuration (template)
├── scripts/           Start, stop, build and deploy scripts
├── deploy/            Reverse proxy configuration and load tests
└── docs/              Guides and demo videos
```

Additional documentation:

- [docs/LANELET2_NAV2_INTEGRATION.md](docs/LANELET2_NAV2_INTEGRATION.md): maps, map server and Nav2
- [docs/PHYSICAL_QCAR.md](docs/PHYSICAL_QCAR.md): physical QCar 2
- [docs/DEPLOYMENT.md](docs/DEPLOYMENT.md): deployment outside a local network
- [docs/LOAD_TESTING.md](docs/LOAD_TESTING.md): measured capacity

## Deploying for a class or online

**Local network.** No extra configuration is required. Run the start script on the host
and share `http://<host IP>:3000` with the students.

**Internet.** Read [docs/DEPLOYMENT.md](docs/DEPLOYMENT.md) before publishing L.A.D on
the internet. The default settings are intended for a trusted local network:

- The terminal is a shell in a container shared by all users.
- rosbridge (port 9090) has no authentication.
- The development settings use a public secret key.

The guide describes the supported setup: a single reverse proxy (Caddy) behind a tunnel,
with a production build of the frontend (`./scripts/build-prod.sh`).

**Capacity.** About 15 to 25 concurrent students, measured on a laptop with the
development server and SQLite. The backend is the limiting component. Several backend
workers with Postgres increase the capacity. Details in
[docs/LOAD_TESTING.md](docs/LOAD_TESTING.md).

## Development

```bash
# Frontend tests (from AVEDU/avedu)
npm test

# Backend tests (from LAD/lad, virtual environment active)
python manage.py test

# Lane perception bench (ROS and Docker are not required)
python scripts/lane_bench/bench_offline.py

# Users online, open terminals, host and container load
python scripts/monitor.py --watch 3
```

**Adding a block.** The interface goes in `AVEDU/avedu/src/components/blocks/<Name>Node.jsx`
and the Python generator in its own file under `blocks/ros2-helpers/`. Register the block
in `ros2-helpers/index.js`, `ros2-helpers/sync.js` and `blocks/index.js`.

**Course content.** Stored in `LAD/lad/fixtures/curriculum_data.json`. Reload it with
`python manage.py load_curriculum`.

## Troubleshooting

| Problem | Solution |
|---|---|
| The terminal cannot connect | The backend must be reachable on port 8000 from the browser, and the ROS 2 container must be running (`docker ps`). |
| The simulator stays "disconnected" | Check that port 9090 is reachable and that the container is running: `docker logs qcar_docker-ros-1`. |
| The simulated car stops responding after long use | Restart the container: `docker restart qcar_docker-ros-1`. |
| Other computers cannot open the page | Use the address printed by the start script, and allow ports 3000, 8000, 9090 and 7000 in the host's firewall. |
| `python3 -m venv` fails on Ubuntu/Debian | `sudo apt-get install python3-venv`, then run the installer again. |
| Linux: "permission denied" on the Docker socket | `sudo usermod -aG docker $USER`, then log out and log in again. |
| The course is empty | Run `python manage.py load_curriculum` from `LAD/lad`. |
| QCar terminal: "Could not log in to the QCar" | Check the IP, user and password of the workspace (click its **QCAR** badge), and that the host can reach the car. |

## Versions

L.A.D uses [semantic versioning](https://semver.org). Each release is one tagged commit
in this repository (`v1.0.0`, `v1.1.0`, …). The current version is in [`VERSION`](VERSION)
and the changes of each version are listed in [`CHANGELOG.md`](CHANGELOG.md).

To use a specific version:

```bash
git fetch --tags
git checkout v1.0.0
```

After updating to a newer version, run the installer again, or at least
`python manage.py migrate` and `npm install`.

## Third-party material

- The QCar model (URDF and meshes under `qcar_docker/qcar`) and the SDCS city map layout
  describe products of [Quanser](https://www.quanser.com). Quanser's software libraries
  are **not** included in this repository. The tool that regenerates the SDCS map
  (`qcar_docker/maps/tools/sdcs_to_lanelet2.py`) requires them.
- The ROS 2 image is based on `osrf/ros:humble-desktop` and uses rosbridge, Nav2, Lanelet2
  and tf2_web_republisher_py, each under its own license.

See [`NOTICE`](NOTICE).

## License

Apache License 2.0. See [`LICENSE`](LICENSE).

© 2025–2026 Nicomedes Pommier
