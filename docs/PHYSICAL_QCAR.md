# Working with a physical QCar 2

L.A.D can edit, run and monitor code on a physical Quanser QCar 2 on the same network as
the host computer. The simulator shows a digital twin of the car.

Test videos of the car on the floor mat are listed in the
[README](../README.md#physical-qcar-2-tests).

## Overview

```
QCar host system (Quanser SDK)                   lad_qcar container on the car (ROS 2 Humble)
  ros2 launch qcar2_nodes qcar2_lad_launch.py      rosbridge :9090, rosapi, web_video_server :8080
  LIDAR, cameras, motors                    ◄──►   L.A.D's packages and maps
                                                   ~/lad_ws  (the workspace you edit from L.A.D)
```

- Quanser's hardware drivers stay on the car's host system. L.A.D code is not built there.
- L.A.D's code runs in the `lad_qcar` container, which talks to the drivers over ROS 2.
- The browser connects directly to the car's rosbridge for telemetry and the twin.
  **The students' computers must also reach the car's IP.**

## 1. Prepare the car (once, and after each L.A.D update)

From the host, with the backend's Python environment active:

```bash
python scripts/deploy_qcar_onboard.py --host <IP of the car>
```

| Option | Meaning |
|---|---|
| `--host` | IP of the car. The script asks for it when it is not given. The `QCAR_IP` environment variable is also accepted. |
| `--user` | SSH user on the car (default `nvidia`, or `QCAR_USERNAME`). |
| `--upload-only` | Upload the files without building or restarting. |

The script asks for the SSH password, or reads it from the `QCAR_PASSWORD` environment
variable. It uploads `qcar_docker/qcar_onboard`, builds the container on the car and
starts it. The container restarts automatically after a reboot.

Then start the hardware nodes in a shell on the car's host system:

```bash
ros2 launch qcar2_nodes qcar2_lad_launch.py
```

## 2. Create a QCar workspace

In **Research**, press **Create Canvas** and enable **Connect to a physical QCar**.
Three fields are shown:

| Field | Value |
|---|---|
| QCar IP address | IP of the car on the local network, for example `192.168.1.50` |
| SSH user | `nvidia` by default |
| SSH password | The car's password |

These values are saved with that workspace only, so different workspaces can use
different cars. The password is stored encrypted on the server and is not returned to
the browser. To edit the values, click the **QCAR** badge on the workspace card.

Configuration files and the repository contain no car data.

## 3. QCar workspace features

- **Files** are the car's `~/lad_ws`, read and written over SFTP.
- **Terminal** opens inside the `lad_qcar` container on the car (or the car's own shell
  if that container is not running).
- **Viz** tab: live telemetry, LIDAR and camera streams from the car.
- **Simulation** tab: digital twin of the car. It follows the motor commands sent to the
  physical car and publishes the pose used by the onboard stack for localization. The
  car has no position sensor, so the physical car and the twin drift apart over time.
- Generated nodes use plain topic names (no workspace namespace) and the Vehicle Interface
  also publishes the car's motor commands. It sends a zero command when it stops.
- The palette includes a **QCar2** group: Teleop, Steering Calibration, Camera & Lane
  Calibration.

## 4. Calibration

The values in `qcar_docker/qcar_onboard/packages/lane_drive` were measured on one car and
one floor mat. Measure the values of your car before autonomous driving:

| What | Block | How |
|---|---|---|
| Steering trim (`steer_offset`) | Steering Calibration | Adjust until the car rolls straight; the block prints the offset. |
| Odometry scale (`speed_scale`) | QCar2 Teleop | Drive a measured distance; scale = measured ÷ shown distance. |
| Camera tilt and lane colours | Camera & Lane Calibration | Tune live while watching the 360° view; it saves a parameter file. |

Start at low speed (`v_ref` 0.2 m/s) and keep the obstacle stop enabled.

## 5. Nav2 on the car

With a Lanelet2 Map block running, in the QCar terminal:

```bash
ros2 launch qcar_bringup nav2_lanelet.launch.py qcar:=true
```

## Server settings

In `LAD/lad/.env`:

| Variable | Default | Meaning |
|---|---|---|
| `QCAR_WORKSPACES` | `all` | Who may create QCar workspaces: `all`, `staff` or `off`. |
| `QCAR_ALLOW_PUBLIC_IP` | `false` | Accept car addresses outside private networks. |
| `QCAR_ROS_WORKSPACE` | `/home/nvidia/lad_ws` | L.A.D's workspace folder on the car. |
| `QCAR_CONTAINER` | `lad_qcar` | Name of the onboard container. |

For a QCar workspace the server opens SSH connections to the IP entered by its owner.
On a server reachable from the internet without a car, set `QCAR_WORKSPACES=off`.

## Troubleshooting

| Problem | Check |
|---|---|
| "Could not log in to the QCar" in the terminal | The IP, user and password of the workspace; that the host can reach the car (`ping`). |
| "The lad_qcar container is not running" | Run `scripts/deploy_qcar_onboard.py` again. |
| Viz stays disconnected | The browser's computer must reach `ws://<car IP>:9090`. |
| A camera shows nothing | Open Viz after the hardware launch is running; the widget retries automatically. |
| The car keeps moving after Ctrl+C | The node was generated by an older version. Generate the Vehicle Interface again. |
