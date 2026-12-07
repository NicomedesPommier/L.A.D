# Changelog

All notable changes to L.A.D are listed here, newest first.
Versions follow [semantic versioning](https://semver.org): `MAJOR.MINOR.PATCH`.

## [1.0.0] - 2026-12-07

First public version.

### Platform
- Course of 12 units with progress tracking per level and objective.
- In-browser IDE per workspace: node canvas that generates ROS 2 nodes, code
  editor, terminal in the ROS 2 container and 3D simulator.
- One ROS namespace per workspace, so several students can share one container.

### Simulation and driving
- Browser simulator of the 1:10 car with LIDAR, cameras, odometry, traffic
  lights, stop signs, pedestrians and other cars.
- Simple map editor (drag and drop) that converts custom maps to the Lanelet2
  map format, map server with routing, and the SDCS city map.
- Nav2 on Lanelet2 maps (Smac Hybrid-A* planner, Regulated Pure Pursuit).
- Modular driving stack built from nodes: route tracker, steering controller
  (pure pursuit, Stanley, PID), speed reference, speed controller, vehicle
  interface with safety stops.
- Equation Law block: control laws written as equations, with live parameters.
- TF and URDF blocks with a 3D preview.

### Experiment tools
- Two-way sync between the generated Python and the blocks.
- Controller A/B bench, parameter sweep, trial archive, graph validation and
  live ROS graph.

### Physical QCar 2
- QCar workspaces: the car's IP address, SSH user and SSH password are entered
  when the workspace is created and stored with it (password encrypted).
  Configuration files contain no robot address.
- Files and terminal on the car, live telemetry, digital twin in the simulator.
- Six test videos of the physical car on the SDCS floor mat (`docs/videos/qcar_*.mp4`,
  no audio).
- Onboard container (`qcar_docker/qcar_onboard`) with odometry, camera lane
  localization, obstacle stop and calibration blocks.

### Deployment
- Installers and start/stop scripts for Linux, macOS and Windows. The host IP
  is autodetected.
- Reverse proxy configuration (Caddy) and a guide for publishing behind a tunnel.
