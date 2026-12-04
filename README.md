# F1Tenth-Repository

**[English](#english) | [Español](#español)**

---

<a name="english"></a>
# English

ROS 2 Humble workspace with the F1TENTH gym simulator, the **Sepang** track and a reactive **Follow the Gap** controller (`gap_node`). Tested on **Ubuntu 22.04**.

This guide is **Part A**: a race with **four cars** on the original Sepang map (no obstacles). Part B, the same race on a map with 5 obstacles, is in [README_PartB.md](README_PartB.md).

- **Car 1** is driven by `gap_node` at normal speed and has to complete **10 laps**.
- **Cars 2, 3 and 4** are slower robots (2.3 m/s) that car 1 has to overtake. They run the **same `gap_node`**; cars 3 and 4 are created only with **ROS remapping**, without changing the code.
- `gap_node` drives using only the LiDAR. It uses a *disparity extender*: every wall or car edge is widened by half the car width plus a safety margin, so the car does not cut corners or hit anything. Steering aims at a point that moves further ahead with speed, and speed changes are gradual.
- After 10 laps, car 1 stops and its terminal prints a summary: the data of every lap, the **fastest** and the **slowest lap**, total time and distance, average and top speed, and total near-collisions.
- RViz shows the **start line in green** and the trajectory of each car in its own color; each trajectory restarts when its car crosses the start line.

![Original Sepang map with four cars at their start positions](docs/sepang_partA_four_cars.png)

*Start positions, 5 m apart on the main straight. Bottom: close-up.*

## Repository layout

```
F1Tenth-Repository/                        # this repository = the colcon workspace
└── src/
    ├── controllers/
    │   └── controllers/gap_node.py         # Follow the Gap controller
    ├── f1tenth_gym_ros/
    │   ├── config/sim_partA_4cars.yaml     # Part A: original map, four cars
    │   ├── config/sim_4cars.yaml           # Part B: obstacle map, four cars
    │   ├── f1tenth_gym_ros/gym_bridge.py   # simulator bridge (up to 4 cars)
    │   ├── f1tenth_gym_ros/lap_visualizer.py  # start line and trajectories in RViz
    │   ├── launch/gym_bridge_launch.py     # starts the simulator, RViz and lap_visualizer
    │   ├── launch/racecar.xacro            # generic car model (cars 3 and 4)
    │   └── maps/Sepang_map.png / .yaml     # original Sepang map
    ├── path_planning/
    └── waypoints/
```

## 1. Requirements

- Ubuntu 22.04
- ROS 2 Humble (desktop install, includes RViz). Follow the official guide:
  <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html>

Install the tools used in the next steps:

```bash
sudo apt update
sudo apt install -y git python3-pip python3-colcon-common-extensions python3-rosdep \
  ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
  ros-humble-ackermann-msgs ros-humble-joint-state-publisher ros-humble-xacro
```

Load ROS 2 automatically in every new terminal (once):

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 2. Install the F1TENTH gym

The simulator core is a Python package that `f1tenth_gym_ros` uses:

```bash
cd $HOME
git clone https://github.com/f1tenth/f1tenth_gym
cd f1tenth_gym && pip3 install -e .
```

## 3. Download the repository

The repository is already a colcon workspace (it contains `src/`), so clone it directly as the workspace folder:

```bash
cd $HOME
git clone https://github.com/CristopherMancilla/F1Tentth-Project---object-avoidance.git F1Tenth-Repository
cd F1Tenth-Repository
```

The last word of `git clone` is the folder name; with `F1Tenth-Repository` the workspace is `~/F1Tenth-Repository`, the path used in this guide. Use the URL of your own repository or fork if it is different.

Install the ROS dependencies of the packages:

```bash
sudo rosdep init        # only the first time; ignore the error if it was already initialized
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
```

## 4. Simulator settings (`sim_partA_4cars.yaml`)

File: `src/f1tenth_gym_ros/config/sim_partA_4cars.yaml`. Set the **absolute** path of the map (replace `<your_user>`; run `echo $HOME` if you are not sure). The start poses place the four cars 5 m apart on the main straight; car 1 must stay at `(0, 0)` because the start line and the lap counter are there:

```yaml
map_path: '/home/<your_user>/F1Tenth-Repository/src/f1tenth_gym_ros/maps/Sepang_map'   # no extension
map_img_ext: '.png'
num_agent: 4
# car 1
sx: 0.0
sy: 0.0
stheta: 0.0
# car 2
sx1: 5.0
sy1: 0.0
stheta1: 0.0
# cars 3 and 4: topics /car3/... and /car4/...
extra_namespaces: ['car3', 'car4']
sx2: 10.0
sy2: 0.86
stheta2: 0.086
sx3: 15.0
sy3: 1.29
stheta3: 0.086
```

The launch file reads the **installed** copy of the config, so build again (step 5) after every change.

## 5. Build (first time and after any change)

```bash
cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

If the build finishes (`Summary: ... finished`) but the terminal does not return the prompt, colcon is stuck sending a desktop notification: press `Ctrl+C` and build with `colcon build --event-handlers desktop_notification-` from then on.

To start from scratch: `rm -rf build install log` and build again.

## 6. Run the simulation with four cars

You need **5 terminals**. In each one, run first:

```bash
cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
source install/setup.bash
```

```bash
# Terminal 1: simulator, original map with four cars
ros2 launch f1tenth_gym_ros gym_bridge_launch.py config:=sim_partA_4cars.yaml

# Terminal 2: car 1 (normal speed)
ros2 run controllers gap_node --ros-args -r __node:=car1_node

# Terminal 3: car 2 (slow)
ros2 run controllers gap_node --ros-args -r __node:=car2_node \
  -p scan_topic:=/opp_scan -p odom_topic:=/opp_racecar/odom -p drive_topic:=/opp_drive \
  -p v_max:=2.3 -p v_min:=1.5 -p pace_initial_cap:=2.3

# Terminal 4: car 3 (slow, remapped to /car3/...)
ros2 run controllers gap_node --ros-args -r __node:=car3_node \
  -r /scan:=/car3/scan -r /ego_racecar/odom:=/car3/odom -r /drive:=/car3/drive \
  -p v_max:=2.3 -p v_min:=1.5 -p pace_initial_cap:=2.3

# Terminal 5: car 4 (slow, remapped to /car4/...)
ros2 run controllers gap_node --ros-args -r __node:=car4_node \
  -r /scan:=/car4/scan -r /ego_racecar/odom:=/car4/odom -r /drive:=/car4/drive \
  -p v_max:=2.3 -p v_min:=1.5 -p pace_initial_cap:=2.3
```

- Wait until RViz shows the map, the four cars and the green start line before starting the cars.
- The simulator only advances when **all four** cars receive commands, so start the four `gap_node` instances; until then the cars stay still.
- Car 1 drives 10 laps (about 15 minutes) and then stops by itself and prints its summary. Stop every terminal with `Ctrl+C`.

| Car | Start pose (x, y, θ) | Max speed | LiDAR | Odometry | Commands | Color in RViz (model / trajectory) |
|---|---|---|---|---|---|---|
| Car 1 | (0, 0, 0) | normal (`gap_node` defaults) | `/scan` | `/ego_racecar/odom` | `/drive` | blue / red |
| Car 2 | (5, 0, 0) | 2.3 m/s | `/opp_scan` | `/opp_racecar/odom` | `/opp_drive` | orange / blue |
| Car 3 | (10, 0.86, 0.086) | 2.3 m/s | `/car3/scan` | `/car3/odom` | `/car3/drive` | green / green |
| Car 4 | (15, 1.29, 0.086) | 2.3 m/s | `/car4/scan` | `/car4/odom` | `/car4/drive` | purple / purple |

**How the remapping works.** By default `gap_node` reads `/scan` and `/ego_racecar/odom` and publishes `/drive`. ROS remapping (`-r old:=new`) changes those names when the node starts, without touching the code: `-r /scan:=/car3/scan -r /ego_racecar/odom:=/car3/odom -r /drive:=/car3/drive` makes a copy of `gap_node` drive car 3, and `-r __node:=car3_node` gives it a unique node name. Car 2 uses the node's topic parameters instead (`-p scan_topic:=/opp_scan ...`); both ways are equivalent. The simulator bridge (`gym_bridge`) publishes the topics and TF frames of cars 3 and 4 (`car3/base_link`, `car3/laser`, …).

### Passing criteria

| Criterion | Target |
|---|---|
| Car 1 laps | 10 consecutive, then it stops |
| Collisions | none (`Near-collisions: 0` in the summary) |

### Custom parameters

Parameters go after `--ros-args` in the `gap_node` command of each car, for example:

```bash
ros2 run controllers gap_node --ros-args -r __node:=car1_node -p target_laps:=3
ros2 run controllers gap_node --ros-args -r __node:=car1_node -p v_max:=10.0 -p safety_margin:=0.30
```

Parameters are read when the node starts; to change one, stop the node (`Ctrl+C`) and run it again.

| Parameter | Default | Meaning |
|---|---|---|
| `target_laps` | 10 | laps before the car stops |
| `target_lap_time` | 60.0 s | desired lap time (`0` disables the regulator) |
| `max_lap_time` | 75.0 s | laps slower than this are marked `TOO SLOW` |
| `v_max` / `v_min` | 14.0 / 2.0 m/s | top speed / lowest speed |
| `pace_initial_cap` | 14.0 m/s | speed cap at the start of the race |
| `max_decel` | 4.0 m/s² | braking used to plan the speed before a wall |
| `brake_margin` | 0.5 m | distance kept before a wall |
| `max_lat_accel` | 12.0 m/s² | lateral acceleration limit in curves |
| `accel_rate` / `decel_rate` | 6.0 / 4.0 m/s² | how fast the speed command may rise / fall |
| `lookahead_min` / `lookahead_gain` / `lookahead_max` | 1.0 m / 0.3 s / 4.0 m | steering aim point: `min + gain × speed`, up to `max` |
| `safety_margin` | 0.25 m | extra clearance added to wall edges |
| `side_clearance` | 0.30 m | the car does not turn towards a side wall closer than this |
| `fov_deg` | 180 | field of view used to choose the direction |
| `scan_topic` / `odom_topic` / `drive_topic` | `/scan` / `/ego_racecar/odom` / `/drive` | topics of the car (or use remapping) |
| `status_period` | 5.0 s | how often the live status line is printed |

Higher `v_max`, `max_decel`, `max_lat_accel` or `decel_rate` give faster laps but can make the car spin, hit a wall or turn around in the tight hairpins.

## 7. What you will see

In each car's terminal, a status line every 5 s and one line per completed lap (see "See the information of each car separately" below). After lap 10, car 1 prints the summary table with the `Lap time (s)` of every lap, `<-- FASTEST` and `<-- SLOWEST`, total time and distance, average and top speed, and total near-collisions (see the results below). `Status` is `OK (<= target)` for laps up to 60 s, `OK (<= max)` up to 75 s and `TOO SLOW` above 75 s.

In RViz (display `LapMarkers`, topic `/lap_markers`):

- **Green line**: start/finish line across the track.
- **Trajectories**: car 1 red, car 2 blue, car 3 green, car 4 purple. Each one is erased and starts again when its car crosses the start line.

Lap times are measured with the computer clock. If the PC is slow, the simulation runs slower than real time and the laps take longer.

### See the information of each car separately

Each car runs in its own terminal (Terminals 2 to 5 of step 6), and every line starts with the name of its car (`[car1]`, `[car2]`, `[car3]`, `[car4]`), so the information of each car is shown separately:

```
[INFO] [car1_node]: [car1] [Lap 3/10] lap time  21.0 s | lap distance  124.6 m | total time  181.6 s | total distance  1075.0 m | speed  7.1 m/s | speed cap 14.0 m/s
[INFO] [car1_node]: [car1] LAP 3/10 DONE | lap time 79.57 s | lap distance 476.4 m | avg speed 5.99 m/s | max speed 8.66 m/s | near-collisions 0
[WARN] [car1_node]: [car1] Near-collision (min range 0.19 m)
```

- **Status line** (every 5 s): current lap, `lap time` and `lap distance` of the current lap, `total time` and `total distance` of the race, `speed` and `speed cap`.
- **End of lap** (`LAP n/10 DONE`): `lap time`, `lap distance`, `avg speed`, `max speed` and the near-collisions of that lap.
- **Final summary** (`RACE FINISHED (car1)`): table with the `Lap time (s)` of every lap, `Total time`, `Average lap time` and the fastest and slowest lap with their `lap time`. Only car 1 completes its 10 laps before the race ends; the slow cars print their summary if they are left running until their 10th lap.

The name comes from the node name (`car3_node` → `car3`); it can also be set with `-p car_name:=<name>`.

To see the live data of each car (position, velocities, LiDAR and commands, one row per second), open one more terminal per car (with the three `cd`/`source` lines of step 6) and run its monitor:

```bash
# car 1
python3 scripts/sim_data_monitor.py --name car1 --odom /ego_racecar/odom --scan /scan --drive /drive
# car 2
python3 scripts/sim_data_monitor.py --name car2 --odom /opp_racecar/odom --scan /opp_scan --drive /opp_drive
# car 3
python3 scripts/sim_data_monitor.py --name car3 --odom /car3/odom --scan /car3/scan --drive /car3/drive
# car 4
python3 scripts/sim_data_monitor.py --name car4 --odom /car4/odom --scan /car4/scan --drive /car4/drive
```

| Column | Meaning |
|---|---|
| `time`, `lap` | seconds since the monitor started, and current lap |
| `x`, `y`, `yaw` | position (m) and heading (deg), from odometry |
| `v_x`, `v_y`, `w_z` | linear velocity (m/s) and angular velocity (rad/s), from odometry |
| `lidar_min`, `@ang`, `front` | closest obstacle (m) and its angle (deg), free distance straight ahead (m), from the LiDAR |
| `cmd_v`, `steer` | speed (m/s) and steering angle (deg) sent by `gap_node` |
| `dist` | distance driven (m) |

Use `--period 0.5` for two rows per second; stop a monitor with `Ctrl+C`.

## 8. Results: four cars, 10 laps (Dec 3 2026)

Full simulator test with `sim_partA_4cars.yaml`. The test ends when car 1 completes its 10 laps.

| Car | Laps | Near-collisions | Contacts with walls | Average lap |
|---|---|---|---|---|
| Car 1 | **10/10** | **0** | **0** | 92.78 s |
| Car 2 | 4 | 0 | 0 | 233.5 s |
| Car 3 | 4 | 0 | 0 | 232.8 s |
| Car 4 | 4 | 0 | 0 | 231.9 s |

Contacts were checked by comparing each car's footprint with the map during the whole test. Car 1 overtook the slow cars without touching them. In lap 4 (185 s, 2.58 m/s average) it caught the group of slow cars where there was no room to pass, so it followed them at their speed instead of forcing the overtake; the other laps took 79.6–90.1 s.

Summary printed by `gap_node` (car 1) at the end:

```
  Lap | Time (s) | Dist (m) | Avg (m/s) | Max (m/s) | Near-coll | Status
  --------------------------------------------------------------------------
    1 |    84.88 |    476.3 |      5.61 |      8.74 |         0 | TOO SLOW
    2 |    80.39 |    477.6 |      5.94 |      8.71 |         0 | TOO SLOW
    3 |    79.57 |    476.4 |      5.99 |      8.66 |         0 | TOO SLOW  <-- FASTEST
    4 |   185.00 |    477.3 |      2.58 |      9.02 |         0 | TOO SLOW  <-- SLOWEST
    5 |    84.77 |    476.0 |      5.62 |      9.00 |         0 | TOO SLOW
    6 |    79.83 |    475.5 |      5.96 |      9.04 |         0 | TOO SLOW
    7 |    83.25 |    476.1 |      5.72 |      9.00 |         0 | TOO SLOW
    8 |    79.62 |    475.8 |      5.98 |      9.02 |         0 | TOO SLOW
    9 |    80.35 |    476.0 |      5.92 |      9.04 |         0 | TOO SLOW
   10 |    90.11 |    476.7 |      5.29 |      9.01 |         0 | TOO SLOW
  --------------------------------------------------------------------------
  Total time:          927.77 s (15.46 min)
  Total distance:      4763.6 m (4.764 km)
  Average speed:       5.13 m/s
  Top speed:           9.04 m/s (lap 6)
  Average lap:         92.78 s (std dev 30.91 s) | average lap distance: 476.4 m
  Laps <= 60 s: 0/10 | laps <= 75 s: 0/10
  Near-collisions:     0
  --------------------------------------------------------------------------
  WINNING LAP (fastest):  lap 3 with 79.57 s (476.4 m, 5.99 m/s average)
  SLOWEST LAP (longest):  lap 4 with 185.00 s (477.3 m, 2.58 m/s average)
  Difference slowest - fastest: 105.43 s
```

## 9. Record the simulation in a rosbag (step by step)

A rosbag saves the messages published on ROS topics while the simulation runs, so the race can be replayed or analyzed later. These steps record, for the four cars, the position and velocities (odometry), the LiDAR data and the controller commands.

| Topic | Type | Data |
|---|---|---|
| `/ego_racecar/odom`, `/opp_racecar/odom`, `/car3/odom`, `/car4/odom` | `nav_msgs/Odometry` | position (`pose.pose.position` x, y) and heading (`pose.pose.orientation`), linear velocity (`twist.twist.linear`) and angular velocity (`twist.twist.angular`, yaw rate in `z`) |
| `/scan`, `/opp_scan`, `/car3/scan`, `/car4/scan` | `sensor_msgs/LaserScan` | LiDAR: 1080 ranges over 270° (`ranges`, `angle_min`, `angle_increment`) |
| `/drive`, `/opp_drive`, `/car3/drive`, `/car4/drive` | `ackermann_msgs/AckermannDriveStamped` | `gap_node` commands: `drive.speed` and `drive.steering_angle` |

You need **6 terminals** (the 5 of step 6 plus one for the recorder); run the three `cd`/`source` lines of step 6 in each one.

**Step 1.** Launch the simulator (Terminal 1 of step 6) and wait for RViz.

**Step 2. Start recording (Terminal 6)** before the cars move, so the whole race is saved:

```bash
mkdir -p bags
ros2 bag record -o bags/partA_4cars_run1 \
  --compression-mode file --compression-format zstd \
  /scan /ego_racecar/odom /drive \
  /opp_scan /opp_racecar/odom /opp_drive \
  /car3/scan /car3/odom /car3/drive \
  /car4/scan /car4/odom /car4/drive
```

- `-o bags/partA_4cars_run1`: folder where the bag is saved. It must not exist; use a new name for every recording.
- `--compression-mode file --compression-format zstd`: compresses the bag when the recording ends. Remove these two options to save it uncompressed.
- The terminal prints `Subscribed to topic ...` for each topic.

**Step 3.** Start the four cars (Terminals 2 to 5 of step 6).

**Step 4. Stop recording.** When car 1 prints `RACE FINISHED`, press `Ctrl+C` in **Terminal 6**. Wait until it finishes compressing (`Compressing file: ...`) before closing the terminal; otherwise the bag is left without `metadata.yaml`. Then stop the cars and the simulator with `Ctrl+C`.

**Step 5. Check the bag:**

```bash
ros2 bag info bags/partA_4cars_run1
```

It must list the 12 topics. If a recording was cut off and has no `metadata.yaml`, rebuild it with `ros2 bag reindex bags/partA_4cars_run1 -s sqlite3`.

**Step 6. Replay the bag (optional)**, with the simulator **stopped**:

```bash
ros2 bag play bags/partA_4cars_run1
# In another terminal, for example:
ros2 topic echo /ego_racecar/odom
```

Replaying a compressed bag decompresses it into a temporary `.db3` file next to it; if playback is interrupted, delete that file to free space (the `.db3.zstd` file is the original).

Bag data files are bigger than GitHub's 100 MB file limit, so `.gitignore` excludes them; keep them locally.

### Download the recorded bags

The recorded rosbag files, with the information of the simulation topics (LiDAR, odometry and drive commands), are in this OneDrive folder: <https://1drv.ms/f/c/2f35172fc5338565/IgAqhQk1vH_aSaoRmRnlvGPbAQwkpdT5j_X8mT9KFZN1gPo?e=ILsada>

After downloading, place each bag folder (with its `metadata.yaml` and data file) inside `bags/` and check it with `ros2 bag info bags/<folder>`.

## Topics

| Topic | Node | Direction | Type |
|---|---|---|---|
| `/scan`, `/opp_scan`, `/car3/scan`, `/car4/scan` | `gap_node` of each car | subscribes | `sensor_msgs/LaserScan` |
| `/ego_racecar/odom`, `/opp_racecar/odom`, `/car3/odom`, `/car4/odom` | `gap_node` of each car, `lap_visualizer` | subscribes | `nav_msgs/Odometry` |
| `/drive`, `/opp_drive`, `/car3/drive`, `/car4/drive` | `gap_node` of each car | publishes | `ackermann_msgs/AckermannDriveStamped` |
| `/lap_markers` | `lap_visualizer` | publishes | `visualization_msgs/MarkerArray` |

## Troubleshooting

| Problem | Solution |
|---|---|
| `Package '...' not found` | run `source /opt/ros/humble/setup.bash` and `source install/setup.bash` in that terminal |
| `executable 'gap_node' not found` | build and source again (step 5) |
| The old map or old settings are used | you changed the config without building; run `colcon build` again |
| `colcon build` finishes but the terminal never returns the prompt | colcon hangs sending a desktop notification; build with `colcon build --event-handlers desktop_notification-` (the build itself is already done) |
| `ModuleNotFoundError: f110_gym` | install the gym again: `cd ~/f1tenth_gym && pip3 install -e .` |
| Missing ROS packages when launching | run the `rosdep install` command of step 3 again |
| RViz does not open: `Authorization required` / `could not connect to display` | the container has no permission to draw on your screen (it happens after restarting the computer or logging in again). On the host, outside the container, run `xhost +SI:localuser:$(whoami)` and launch the simulator again |
| RViz closes right after opening | try software rendering: `export LIBGL_ALWAYS_SOFTWARE=1` before launching |
| `libGL error` / `MESA` messages | no GPU access (e.g. inside a container); RViz still works with software rendering |
| `UserWarning: Chosen integrator is RK4` | informational message from the gym; it is not an error |
| None of the four cars moves | the simulator waits for commands from **all four** cars: check that `car1_node` … `car4_node` are running (`ros2 node list`) |
| Car 3 or 4 does not move but the others do | check the remapping: `ros2 node info /car3_node` must show `/car3/scan`, `/car3/odom` and `/car3/drive` |
| A car is stuck in a wall | stop everything and launch the simulator again: the cars go back to their start poses |
| Laps are not counted | the car must cross the green line in the driving direction (+x) |
| A car touches the walls or spins | lower `v_max`, `max_lat_accel` or `decel_rate`, or raise `safety_margin` |

## Videos

- Part A, simulation video (Sepang, 10 laps): <https://youtu.be/0oTz_tAV8ZI>
- Part B, simulation video (four cars on the obstacle map): <https://youtu.be/hE7hpjz9QAI>. Details in [README_PartB.md](README_PartB.md).
- Earlier Part B video (two cars): <https://youtu.be/u4fPRraASSs>

---

<a name="español"></a>
# Español

Workspace de ROS 2 Humble con el simulador F1TENTH gym, la pista **Sepang** y un controlador reactivo **Follow the Gap** (`gap_node`). Probado en **Ubuntu 22.04**.

Esta guía es la **Parte A**: una carrera con **cuatro carros** en el mapa original de Sepang (sin obstáculos). La Parte B, la misma carrera en un mapa con 5 obstáculos, está en [README_PartB.md](README_PartB.md).

- El **carro 1** lo maneja `gap_node` a velocidad normal y tiene que completar **10 vueltas**.
- Los **carros 2, 3 y 4** son robots más lentos (2.3 m/s) que el carro 1 tiene que adelantar. Usan el **mismo `gap_node`**; los carros 3 y 4 se crean solo con **remapeo de ROS**, sin cambiar el código.
- `gap_node` maneja usando solo el LiDAR. Usa un *disparity extender*: cada borde de pared o de carro se ensancha medio ancho del carro más un margen de seguridad, para que el carro no corte las curvas ni choque. La dirección apunta a un punto que se aleja con la velocidad, y los cambios de velocidad son graduales.
- Al terminar las 10 vueltas, el carro 1 se detiene y su terminal muestra un resumen: los datos de cada vuelta, la vuelta **más rápida** y la **más lenta**, tiempo y distancia total, velocidad promedio y máxima, y total de casi-colisiones.
- RViz muestra la **línea de inicio en verde** y la trayectoria de cada carro en su color; cada trayectoria se reinicia cuando su carro cruza la línea de inicio.

![Mapa original de Sepang con cuatro carros en su posición inicial](docs/sepang_partA_four_cars.png)

*Posiciones iniciales, separadas 5 m en la recta principal. Abajo: detalle.*

## Estructura del repositorio

```
F1Tenth-Repository/                        # este repositorio = el workspace de colcon
└── src/
    ├── controllers/
    │   └── controllers/gap_node.py         # controlador Follow the Gap
    ├── f1tenth_gym_ros/
    │   ├── config/sim_partA_4cars.yaml     # Parte A: mapa original, cuatro carros
    │   ├── config/sim_4cars.yaml           # Parte B: mapa con obstáculos, cuatro carros
    │   ├── f1tenth_gym_ros/gym_bridge.py   # puente del simulador (hasta 4 carros)
    │   ├── f1tenth_gym_ros/lap_visualizer.py  # línea de inicio y trayectorias en RViz
    │   ├── launch/gym_bridge_launch.py     # inicia el simulador, RViz y lap_visualizer
    │   ├── launch/racecar.xacro            # modelo genérico de carro (carros 3 y 4)
    │   └── maps/Sepang_map.png / .yaml     # mapa original de Sepang
    ├── path_planning/
    └── waypoints/
```

## 1. Requisitos

- Ubuntu 22.04
- ROS 2 Humble (instalación de escritorio, incluye RViz). Sigue la guía oficial:
  <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html>

Instala las herramientas que se usan en los siguientes pasos:

```bash
sudo apt update
sudo apt install -y git python3-pip python3-colcon-common-extensions python3-rosdep \
  ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
  ros-humble-ackermann-msgs ros-humble-joint-state-publisher ros-humble-xacro
```

Carga ROS 2 automáticamente en cada terminal nueva (una sola vez):

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 2. Instalar el F1TENTH gym

El núcleo del simulador es un paquete de Python que usa `f1tenth_gym_ros`:

```bash
cd $HOME
git clone https://github.com/f1tenth/f1tenth_gym
cd f1tenth_gym && pip3 install -e .
```

## 3. Descargar el repositorio

El repositorio ya es un workspace de colcon (contiene `src/`), así que se clona directamente como la carpeta del workspace:

```bash
cd $HOME
git clone https://github.com/CristopherMancilla/F1Tentth-Project---object-avoidance.git F1Tenth-Repository
cd F1Tenth-Repository
```

La última palabra de `git clone` es el nombre de la carpeta; con `F1Tenth-Repository` el workspace queda en `~/F1Tenth-Repository`, la ruta que usa esta guía. Si tu repositorio o fork tiene otra URL, usa esa.

Instala las dependencias de ROS de los paquetes:

```bash
sudo rosdep init        # solo la primera vez; ignora el error si ya estaba inicializado
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
```

## 4. Configuración del simulador (`sim_partA_4cars.yaml`)

Archivo: `src/f1tenth_gym_ros/config/sim_partA_4cars.yaml`. Escribe la ruta **absoluta** del mapa (reemplaza `<tu_usuario>`; ejecuta `echo $HOME` si no estás seguro). Las poses iniciales colocan los cuatro carros a 5 m entre sí en la recta principal; el carro 1 debe quedar en `(0, 0)` porque ahí están la línea de inicio y el contador de vueltas:

```yaml
map_path: '/home/<tu_usuario>/F1Tenth-Repository/src/f1tenth_gym_ros/maps/Sepang_map'   # sin extensión
map_img_ext: '.png'
num_agent: 4
# carro 1
sx: 0.0
sy: 0.0
stheta: 0.0
# carro 2
sx1: 5.0
sy1: 0.0
stheta1: 0.0
# carros 3 y 4: tópicos /car3/... y /car4/...
extra_namespaces: ['car3', 'car4']
sx2: 10.0
sy2: 0.86
stheta2: 0.086
sx3: 15.0
sy3: 1.29
stheta3: 0.086
```

El launch lee la copia **instalada** de la configuración, así que vuelve a compilar (paso 5) después de cada cambio.

## 5. Compilar (la primera vez y después de cualquier cambio)

```bash
cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

Si la compilación termina (`Summary: ... finished`) pero la terminal no devuelve el prompt, colcon se quedó enviando una notificación de escritorio: presiona `Ctrl+C` y compila con `colcon build --event-handlers desktop_notification-` desde entonces.

Para empezar de cero: `rm -rf build install log` y compila de nuevo.

## 6. Correr la simulación con cuatro carros

Se necesitan **5 terminales**. En cada una, ejecuta primero:

```bash
cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
source install/setup.bash
```

```bash
# Terminal 1: simulador, mapa original con cuatro carros
ros2 launch f1tenth_gym_ros gym_bridge_launch.py config:=sim_partA_4cars.yaml

# Terminal 2: carro 1 (velocidad normal)
ros2 run controllers gap_node --ros-args -r __node:=car1_node

# Terminal 3: carro 2 (lento)
ros2 run controllers gap_node --ros-args -r __node:=car2_node \
  -p scan_topic:=/opp_scan -p odom_topic:=/opp_racecar/odom -p drive_topic:=/opp_drive \
  -p v_max:=2.3 -p v_min:=1.5 -p pace_initial_cap:=2.3

# Terminal 4: carro 3 (lento, remapeado a /car3/...)
ros2 run controllers gap_node --ros-args -r __node:=car3_node \
  -r /scan:=/car3/scan -r /ego_racecar/odom:=/car3/odom -r /drive:=/car3/drive \
  -p v_max:=2.3 -p v_min:=1.5 -p pace_initial_cap:=2.3

# Terminal 5: carro 4 (lento, remapeado a /car4/...)
ros2 run controllers gap_node --ros-args -r __node:=car4_node \
  -r /scan:=/car4/scan -r /ego_racecar/odom:=/car4/odom -r /drive:=/car4/drive \
  -p v_max:=2.3 -p v_min:=1.5 -p pace_initial_cap:=2.3
```

- Espera a que RViz muestre el mapa, los cuatro carros y la línea de inicio verde antes de iniciar los carros.
- El simulador solo avanza cuando **los cuatro** carros reciben comandos, así que hay que iniciar los cuatro `gap_node`; mientras tanto los carros se quedan quietos.
- El carro 1 da 10 vueltas (unos 15 minutos), se detiene solo y muestra su resumen. Detén todas las terminales con `Ctrl+C`.

| Carro | Pose inicial (x, y, θ) | Velocidad máxima | LiDAR | Odometría | Comandos | Color en RViz (modelo / trayectoria) |
|---|---|---|---|---|---|---|
| Carro 1 | (0, 0, 0) | normal (valores por defecto de `gap_node`) | `/scan` | `/ego_racecar/odom` | `/drive` | azul / rojo |
| Carro 2 | (5, 0, 0) | 2.3 m/s | `/opp_scan` | `/opp_racecar/odom` | `/opp_drive` | naranja / azul |
| Carro 3 | (10, 0.86, 0.086) | 2.3 m/s | `/car3/scan` | `/car3/odom` | `/car3/drive` | verde / verde |
| Carro 4 | (15, 1.29, 0.086) | 2.3 m/s | `/car4/scan` | `/car4/odom` | `/car4/drive` | morado / morado |

**Cómo funciona el remapeo.** Por defecto `gap_node` lee `/scan` y `/ego_racecar/odom` y publica en `/drive`. El remapeo de ROS (`-r viejo:=nuevo`) cambia esos nombres al iniciar el nodo, sin tocar el código: `-r /scan:=/car3/scan -r /ego_racecar/odom:=/car3/odom -r /drive:=/car3/drive` hace que una copia de `gap_node` maneje el carro 3, y `-r __node:=car3_node` le da un nombre de nodo único. El carro 2 usa en cambio los parámetros de tópicos del nodo (`-p scan_topic:=/opp_scan ...`); las dos formas son equivalentes. El puente del simulador (`gym_bridge`) publica los tópicos y marcos TF de los carros 3 y 4 (`car3/base_link`, `car3/laser`, …).

### Criterios de aprobación

| Criterio | Objetivo |
|---|---|
| Vueltas del carro 1 | 10 consecutivas, y luego se detiene |
| Colisiones | ninguna (`Near-collisions: 0` en el resumen) |

### Parámetros personalizados

Los parámetros van después de `--ros-args` en el comando `gap_node` de cada carro, por ejemplo:

```bash
ros2 run controllers gap_node --ros-args -r __node:=car1_node -p target_laps:=3
ros2 run controllers gap_node --ros-args -r __node:=car1_node -p v_max:=10.0 -p safety_margin:=0.30
```

Los parámetros se leen al iniciar el nodo; para cambiar uno, detén el nodo (`Ctrl+C`) y vuelve a ejecutarlo.

| Parámetro | Por defecto | Significado |
|---|---|---|
| `target_laps` | 10 | vueltas antes de que el carro se detenga |
| `target_lap_time` | 60.0 s | tiempo deseado por vuelta (`0` desactiva el regulador) |
| `max_lap_time` | 75.0 s | las vueltas más lentas se marcan `TOO SLOW` |
| `v_max` / `v_min` | 14.0 / 2.0 m/s | velocidad máxima / mínima |
| `pace_initial_cap` | 14.0 m/s | límite de velocidad al inicio de la carrera |
| `max_decel` | 4.0 m/s² | frenado usado para planear la velocidad antes de una pared |
| `brake_margin` | 0.5 m | distancia que se deja antes de una pared |
| `max_lat_accel` | 12.0 m/s² | límite de aceleración lateral en curvas |
| `accel_rate` / `decel_rate` | 6.0 / 4.0 m/s² | qué tan rápido puede subir / bajar la velocidad pedida |
| `lookahead_min` / `lookahead_gain` / `lookahead_max` | 1.0 m / 0.3 s / 4.0 m | punto al que apunta la dirección: `min + gain × velocidad`, hasta `max` |
| `safety_margin` | 0.25 m | holgura extra que se agrega a los bordes de pared |
| `side_clearance` | 0.30 m | el carro no gira hacia una pared lateral más cercana que esto |
| `fov_deg` | 180 | campo de visión usado para elegir la dirección |
| `scan_topic` / `odom_topic` / `drive_topic` | `/scan` / `/ego_racecar/odom` / `/drive` | tópicos del carro (o usar remapeo) |
| `status_period` | 5.0 s | cada cuánto se imprime la línea de estado |

Subir `v_max`, `max_decel`, `max_lat_accel` o `decel_rate` da vueltas más rápidas, pero el carro puede trompear, chocar o dar la vuelta en las horquillas cerradas.

## 7. Qué verás

En la terminal de cada carro, una línea de estado cada 5 s y una línea por cada vuelta completada (ver "Ver la información de cada carro por separado" abajo). Al terminar la vuelta 10, el carro 1 muestra la tabla de resumen con el `Lap time (s)` de cada vuelta, `<-- FASTEST` y `<-- SLOWEST`, tiempo y distancia total, velocidad promedio y máxima, y total de casi-colisiones (ver los resultados abajo). `Status` es `OK (<= target)` para vueltas de hasta 60 s, `OK (<= max)` hasta 75 s y `TOO SLOW` por encima de 75 s.

En RViz (display `LapMarkers`, tópico `/lap_markers`):

- **Línea verde**: línea de inicio/meta atravesando la pista.
- **Trayectorias**: carro 1 rojo, carro 2 azul, carro 3 verde, carro 4 morado. Cada una se borra y empieza de nuevo cuando su carro cruza la línea de inicio.

Los tiempos de vuelta se miden con el reloj de la computadora. Si la PC es lenta, la simulación corre más lento que el tiempo real y las vueltas tardan más.

### Ver la información de cada carro por separado

Cada carro corre en su propia terminal (Terminales 2 a 5 del paso 6), y cada línea empieza con el nombre de su carro (`[car1]`, `[car2]`, `[car3]`, `[car4]`), así que la información de cada carro se muestra por separado:

```
[INFO] [car1_node]: [car1] [Lap 3/10] lap time  21.0 s | lap distance  124.6 m | total time  181.6 s | total distance  1075.0 m | speed  7.1 m/s | speed cap 14.0 m/s
[INFO] [car1_node]: [car1] LAP 3/10 DONE | lap time 79.57 s | lap distance 476.4 m | avg speed 5.99 m/s | max speed 8.66 m/s | near-collisions 0
[WARN] [car1_node]: [car1] Near-collision (min range 0.19 m)
```

- **Línea de estado** (cada 5 s): vuelta actual, `lap time` (tiempo de vuelta) y `lap distance` de la vuelta actual, `total time` (tiempo total) y `total distance` de la carrera, `speed` (velocidad) y `speed cap` (límite de velocidad).
- **Fin de vuelta** (`LAP n/10 DONE`): `lap time`, `lap distance`, `avg speed`, `max speed` y las casi-colisiones de esa vuelta.
- **Resumen final** (`RACE FINISHED (car1)`): tabla con el `Lap time (s)` de cada vuelta, `Total time`, `Average lap time` y la vuelta más rápida y la más lenta con su `lap time`. Solo el carro 1 completa sus 10 vueltas antes de que termine la carrera; los carros lentos muestran su resumen si se dejan corriendo hasta su vuelta 10.

El nombre sale del nombre del nodo (`car3_node` → `car3`); también se puede fijar con `-p car_name:=<nombre>`.

Para ver los datos en vivo de cada carro (posición, velocidades, LiDAR y comandos, una fila por segundo), abre una terminal más por carro (con las tres líneas `cd`/`source` del paso 6) y ejecuta su monitor:

```bash
# car 1
python3 scripts/sim_data_monitor.py --name car1 --odom /ego_racecar/odom --scan /scan --drive /drive
# car 2
python3 scripts/sim_data_monitor.py --name car2 --odom /opp_racecar/odom --scan /opp_scan --drive /opp_drive
# car 3
python3 scripts/sim_data_monitor.py --name car3 --odom /car3/odom --scan /car3/scan --drive /car3/drive
# car 4
python3 scripts/sim_data_monitor.py --name car4 --odom /car4/odom --scan /car4/scan --drive /car4/drive
```

| Columna | Significado |
|---|---|
| `time`, `lap` | segundos desde que inició el monitor, y vuelta actual |
| `x`, `y`, `yaw` | posición (m) y orientación (grados), de la odometría |
| `v_x`, `v_y`, `w_z` | velocidad lineal (m/s) y velocidad angular (rad/s), de la odometría |
| `lidar_min`, `@ang`, `front` | obstáculo más cercano (m) y su ángulo (grados), distancia libre al frente (m), del LiDAR |
| `cmd_v`, `steer` | velocidad (m/s) y ángulo de dirección (grados) que envía `gap_node` |
| `dist` | distancia recorrida (m) |

Usa `--period 0.5` para dos filas por segundo; detén un monitor con `Ctrl+C`.

## 8. Resultados: cuatro carros, 10 vueltas (3-dic-2026)

Prueba completa en el simulador con `sim_partA_4cars.yaml`. La prueba termina cuando el carro 1 completa sus 10 vueltas.

| Carro | Vueltas | Casi-colisiones | Contactos con paredes | Vuelta promedio |
|---|---|---|---|---|
| Carro 1 | **10/10** | **0** | **0** | 92.78 s |
| Carro 2 | 4 | 0 | 0 | 233.5 s |
| Carro 3 | 4 | 0 | 0 | 232.8 s |
| Carro 4 | 4 | 0 | 0 | 231.9 s |

Los contactos se verificaron comparando la huella de cada carro con el mapa durante toda la prueba. El carro 1 adelantó a los carros lentos sin tocarlos. En la vuelta 4 (185 s, 2.58 m/s de promedio) alcanzó al grupo de carros lentos donde no había espacio para pasar, así que los siguió a su velocidad en lugar de forzar el adelantamiento; las demás vueltas duraron entre 79.6 y 90.1 s.

Resumen impreso por `gap_node` (carro 1) al terminar:

```
  Lap | Time (s) | Dist (m) | Avg (m/s) | Max (m/s) | Near-coll | Status
  --------------------------------------------------------------------------
    1 |    84.88 |    476.3 |      5.61 |      8.74 |         0 | TOO SLOW
    2 |    80.39 |    477.6 |      5.94 |      8.71 |         0 | TOO SLOW
    3 |    79.57 |    476.4 |      5.99 |      8.66 |         0 | TOO SLOW  <-- FASTEST
    4 |   185.00 |    477.3 |      2.58 |      9.02 |         0 | TOO SLOW  <-- SLOWEST
    5 |    84.77 |    476.0 |      5.62 |      9.00 |         0 | TOO SLOW
    6 |    79.83 |    475.5 |      5.96 |      9.04 |         0 | TOO SLOW
    7 |    83.25 |    476.1 |      5.72 |      9.00 |         0 | TOO SLOW
    8 |    79.62 |    475.8 |      5.98 |      9.02 |         0 | TOO SLOW
    9 |    80.35 |    476.0 |      5.92 |      9.04 |         0 | TOO SLOW
   10 |    90.11 |    476.7 |      5.29 |      9.01 |         0 | TOO SLOW
  --------------------------------------------------------------------------
  Total time:          927.77 s (15.46 min)
  Total distance:      4763.6 m (4.764 km)
  Average speed:       5.13 m/s
  Top speed:           9.04 m/s (lap 6)
  Average lap:         92.78 s (std dev 30.91 s) | average lap distance: 476.4 m
  Laps <= 60 s: 0/10 | laps <= 75 s: 0/10
  Near-collisions:     0
  --------------------------------------------------------------------------
  WINNING LAP (fastest):  lap 3 with 79.57 s (476.4 m, 5.99 m/s average)
  SLOWEST LAP (longest):  lap 4 with 185.00 s (477.3 m, 2.58 m/s average)
  Difference slowest - fastest: 105.43 s
```

## 9. Grabar la simulación en un rosbag (paso a paso)

Un rosbag guarda los mensajes publicados en los tópicos de ROS mientras corre la simulación, para reproducir o analizar la carrera después. Estos pasos graban, para los cuatro carros, la posición y las velocidades (odometría), los datos del LiDAR y los comandos del controlador.

| Tópico | Tipo | Datos |
|---|---|---|
| `/ego_racecar/odom`, `/opp_racecar/odom`, `/car3/odom`, `/car4/odom` | `nav_msgs/Odometry` | posición (`pose.pose.position` x, y) y orientación (`pose.pose.orientation`), velocidad lineal (`twist.twist.linear`) y velocidad angular (`twist.twist.angular`, giro en `z`) |
| `/scan`, `/opp_scan`, `/car3/scan`, `/car4/scan` | `sensor_msgs/LaserScan` | LiDAR: 1080 distancias en 270° (`ranges`, `angle_min`, `angle_increment`) |
| `/drive`, `/opp_drive`, `/car3/drive`, `/car4/drive` | `ackermann_msgs/AckermannDriveStamped` | comandos de `gap_node`: `drive.speed` y `drive.steering_angle` |

Se necesitan **6 terminales** (las 5 del paso 6 más una para la grabación); ejecuta en cada una las tres líneas `cd`/`source` del paso 6.

**Paso 1.** Lanza el simulador (Terminal 1 del paso 6) y espera a RViz.

**Paso 2. Empezar a grabar (Terminal 6)** antes de que los carros se muevan, para guardar toda la carrera:

```bash
mkdir -p bags
ros2 bag record -o bags/partA_4cars_run1 \
  --compression-mode file --compression-format zstd \
  /scan /ego_racecar/odom /drive \
  /opp_scan /opp_racecar/odom /opp_drive \
  /car3/scan /car3/odom /car3/drive \
  /car4/scan /car4/odom /car4/drive
```

- `-o bags/partA_4cars_run1`: carpeta donde se guarda el bag. No debe existir; usa un nombre nuevo en cada grabación.
- `--compression-mode file --compression-format zstd`: comprime el bag al terminar la grabación. Quita estas dos opciones para guardarlo sin comprimir.
- La terminal muestra `Subscribed to topic ...` por cada tópico.

**Paso 3.** Inicia los cuatro carros (Terminales 2 a 5 del paso 6).

**Paso 4. Detener la grabación.** Cuando el carro 1 muestre `RACE FINISHED`, presiona `Ctrl+C` en la **Terminal 6**. Espera a que termine de comprimir (`Compressing file: ...`) antes de cerrar la terminal; si no, el bag queda sin `metadata.yaml`. Luego detén los carros y el simulador con `Ctrl+C`.

**Paso 5. Revisar el bag:**

```bash
ros2 bag info bags/partA_4cars_run1
```

Debe listar los 12 tópicos. Si una grabación se cortó y no tiene `metadata.yaml`, reconstrúyelo con `ros2 bag reindex bags/partA_4cars_run1 -s sqlite3`.

**Paso 6. Reproducir el bag (opcional)**, con el simulador **detenido**:

```bash
ros2 bag play bags/partA_4cars_run1
# En otra terminal, por ejemplo:
ros2 topic echo /ego_racecar/odom
```

Al reproducir un bag comprimido, se descomprime en un archivo temporal `.db3` junto a él; si la reproducción se interrumpe, borra ese archivo para liberar espacio (el `.db3.zstd` es el original).

Los archivos de datos de los bags superan el límite de 100 MB por archivo de GitHub, así que `.gitignore` los excluye; guárdalos localmente.

### Descargar los bags grabados

Los archivos rosbag grabados, con la información de los tópicos de la simulación (LiDAR, odometría y comandos), están en esta carpeta de OneDrive: <https://1drv.ms/f/c/2f35172fc5338565/IgAqhQk1vH_aSaoRmRnlvGPbAQwkpdT5j_X8mT9KFZN1gPo?e=ILsada>

Después de descargarlos, coloca cada carpeta del bag (con su `metadata.yaml` y su archivo de datos) dentro de `bags/` y revísala con `ros2 bag info bags/<carpeta>`.

## Tópicos

| Tópico | Nodo | Dirección | Tipo |
|---|---|---|---|
| `/scan`, `/opp_scan`, `/car3/scan`, `/car4/scan` | `gap_node` de cada carro | se suscribe | `sensor_msgs/LaserScan` |
| `/ego_racecar/odom`, `/opp_racecar/odom`, `/car3/odom`, `/car4/odom` | `gap_node` de cada carro, `lap_visualizer` | se suscribe | `nav_msgs/Odometry` |
| `/drive`, `/opp_drive`, `/car3/drive`, `/car4/drive` | `gap_node` de cada carro | publica | `ackermann_msgs/AckermannDriveStamped` |
| `/lap_markers` | `lap_visualizer` | publica | `visualization_msgs/MarkerArray` |

## Solución de problemas

| Problema | Solución |
|---|---|
| `Package '...' not found` | ejecuta `source /opt/ros/humble/setup.bash` y `source install/setup.bash` en esa terminal |
| `executable 'gap_node' not found` | compila y haz `source` de nuevo (paso 5) |
| Se usa el mapa o la configuración anterior | cambiaste la configuración sin compilar; ejecuta `colcon build` otra vez |
| `colcon build` termina pero la terminal no devuelve el prompt | colcon se queda esperando al enviar una notificación de escritorio; compila con `colcon build --event-handlers desktop_notification-` (la compilación ya terminó) |
| `ModuleNotFoundError: f110_gym` | instala de nuevo el gym: `cd ~/f1tenth_gym && pip3 install -e .` |
| Faltan paquetes de ROS al lanzar | ejecuta otra vez el `rosdep install` del paso 3 |
| RViz no abre: `Authorization required` / `could not connect to display` | el contenedor no tiene permiso para dibujar en tu pantalla (pasa al reiniciar la computadora o volver a iniciar sesión). En el host, fuera del contenedor, ejecuta `xhost +SI:localuser:$(whoami)` y vuelve a lanzar el simulador |
| RViz se cierra al abrir | prueba renderizado por software: `export LIBGL_ALWAYS_SOFTWARE=1` antes de lanzar |
| Mensajes `libGL error` / `MESA` | no hay acceso a la GPU (por ejemplo, dentro de un contenedor); RViz funciona igual con renderizado por software |
| `UserWarning: Chosen integrator is RK4` | mensaje informativo del gym; no es un error |
| Ninguno de los cuatro carros se mueve | el simulador espera comandos de **los cuatro** carros: revisa que estén corriendo `car1_node` … `car4_node` (`ros2 node list`) |
| El carro 3 o 4 no se mueve pero los demás sí | revisa el remapeo: `ros2 node info /car3_node` debe mostrar `/car3/scan`, `/car3/odom` y `/car3/drive` |
| Un carro queda atascado en una pared | detén todo y vuelve a lanzar el simulador: los carros vuelven a sus poses iniciales |
| No se cuentan las vueltas | el carro debe cruzar la línea verde en el sentido de la marcha (+x) |
| Un carro toca las paredes o trompea | baja `v_max`, `max_lat_accel` o `decel_rate`, o sube `safety_margin` |

## Videos

- Parte A, video de la simulación (Sepang, 10 vueltas): <https://youtu.be/0oTz_tAV8ZI>
- Parte B, video de la simulación (cuatro carros en el mapa con obstáculos): <https://youtu.be/hE7hpjz9QAI>. Detalles en [README_PartB.md](README_PartB.md).
- Video anterior de la Parte B (dos carros): <https://youtu.be/u4fPRraASSs>
