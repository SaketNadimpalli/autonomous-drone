# Autonomous Drone

An indoor drone that maps and explores a house by itself. It is built in simulation
first, in 2D at a fixed height and then in full 3D, before moving to real hardware.

SLAM uses `slam_toolbox`. The planning and exploration algorithms are our own.

**Status:** in simulation, the drone takes off, lands, follows velocity commands, and
publishes odometry, lidar scans and depth camera points. SLAM maps the house as it flies and
corrects the drone's position. Without GPS, PX4 flies on that position. Click a goal in RViz
and it flies there by itself, or call `/explore` and it maps the whole house by itself.

Problems, causes and fixes are written up in the [journal](JOURNAL.md).

## Requirements

- Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic
- `ros-humble-ros-gzharmonic` (the plain `ros-gz` packages are for an older Gazebo)
- `ros-humble-slam-toolbox`
- PX4 v1.17.0 in `~/PX4-Autopilot`, built once with `make px4_sitl`
- Micro XRCE-DDS Agent v2.4.3
- [px4_msgs](https://github.com/PX4/px4_msgs) on `release/1.17`

## Layout

This repo sits in the `src` folder of a ROS 2 workspace, next to `px4_msgs`:

```
~/drone_ws/src/
├── px4_msgs/               PX4 message definitions (separate repo)
└── autonomous-drone/       this repo, one ROS package per job
    ├── drone_bringup/      launch files and settings
    ├── drone_description/  Gazebo models of the drone, and test worlds
    ├── drone_glass/        glass the sensors cannot see, marked by hand in RViz
    ├── drone_floors/       which floor the drone is on, and the stairs between them
    ├── drone_exploration/  chooses where to fly next, to see the whole house
    ├── drone_msgs/         our own message types
    ├── drone_height/       the height, from the rangefinder
    ├── drone_panel/        the buttons in RViz, in C++
    ├── drone_planning/     the safety map, A* routes across it, and following them
    ├── drone_ui/           the goal you can drag in RViz
    ├── drone_slam/         feeds scans to SLAM, and finds the drone on its map
    ├── drone_voxels/       the 3D map, from the depth camera
    └── px4_adapter/        the only node that talks to PX4
```

## Build

```bash
mkdir -p ~/drone_ws/src && cd ~/drone_ws/src
git clone -b release/1.17 https://github.com/PX4/px4_msgs.git
git clone https://github.com/SaketNadimpalli/autonomous-drone.git
cd ~/drone_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## Run

Source the workspace in each terminal: `source ~/drone_ws/install/setup.bash`.

```bash
ros2 launch drone_bringup drone.launch.py              # everything; Ctrl+C stops it all
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # keyboard control, second terminal
```

Take off, explore, use the stairs and land with the buttons in RViz: the **Drone** panel, on the left
below the camera image. If you close it, get it back with Panels > Add New Panel > DronePanel.

The same from a terminal:

```bash
ros2 service call /takeoff std_srvs/srv/Trigger
ros2 service call /explore std_srvs/srv/Trigger   # map the house by itself
ros2 service call /use_stairs std_srvs/srv/Trigger   # to the other floor, see Stairs
ros2 service call /land std_srvs/srv/Trigger
```

### Launch files

| File | Starts |
|---|---|
| `drone.launch.py` | All modules. Switch any off, for example `control:=false` |
| `sim.launch.py` | Gazebo, PX4, the XRCE-DDS agent, and the bridge for the clock and sensors |
| `control.launch.py` | The PX4 adapter |
| `slam.launch.py` | A `slam_toolbox` for each floor, the scan filter and the scan matcher |
| `floors.launch.py` | The floor keeper, and the stairs you mark in RViz |
| `height.launch.py` | The height tracker |
| `voxels.launch.py` | The voxel mapper, for the 3D map |
| `planning.launch.py` | The safety map, the route planner and the route follower |
| `ui.launch.py` | The goal you can drag in RViz |
| `glass.launch.py` | The glass marker, for glass you mark in RViz |
| `exploration.launch.py` | The explorer, which waits for `/explore` |
| `frames.launch.py` | The fixed transforms |
| `rviz.launch.py` | RViz with the saved view |

| Option | Default | Meaning |
|---|---|---|
| `model` | `x500_explorer` | Drone model, from `drone_description` or PX4 |
| `world` | `house` | Gazebo world, from `drone_description` or PX4. `default` is empty |
| `gps` | `false` | Set `true` to fly with GPS. SLAM then only watches |
| `max_floors` | `2` | Most floors it can map. Each has its own `slam_toolbox` |
| `headless` | `false` | Run without the Gazebo window |
| `use_sim_time` | `true` | Run on the Gazebo clock. Set `false` on a real drone |
| `log_level` | `info` | `debug` prints every state, command and PX4 answer |

Node settings live in `drone_bringup/config`.

**To add a module:** write `<name>.launch.py` in `drone_bringup/launch`, then add its name
to `MODULES` in `drone.launch.py`. It gets its own on/off switch.

### The drone

`x500_explorer`, in `drone_description/models`, is PX4's `x500` plus our sensors. It flies with
PX4's stock x500 settings (airframe 4001), so PX4's files stay unchanged.

| Sensor | Topic | Frame | Details |
|---|---|---|---|
| Lidar | `/scan` | `lidar_link` | Top centre, 360 degrees, 1440 beams, 30 Hz, 0.1 to 30 m |
| Camera | `/camera/image` | `camera_optical_link` | Colour, 640 x 480, 15 Hz |
| | `/camera/depth_image` | `camera_optical_link` | Metres forward per pixel, 640 x 480, 15 Hz, 0.2 to 19 m |
| | `/camera/camera_info` | `camera_optical_link` | Lens numbers for both images |
| | `/camera/points` | `camera_link` | 3D points, 320 x 240, 15 Hz |
| Rangefinder | `/range` | `lidar_sensor_link` | Underneath, one beam straight down, 50 Hz, 0.1 to 30 m |
| Optical flow | PX4 only | `flow_link` | Underneath, 50 Hz. Sideways speed from watching the floor |

PX4 reads the rangefinder and optical flow directly, and looks for them by name, so
`lidar_sensor_link` and `flow_link` must keep those names. `/range` is a copy for ROS.

Optical flow needs detail to track. The house floor has a wood pattern for this; over plain
surfaces, such as the table top, it stops working and the position estimate gets worse.

The camera is at the front, below the propellers, and sees 73 degrees across and 58 up and
down. `inf` means nothing in range. Subscribe to its images and points with **reliable** QoS
(the rclpy default): best effort loses about a quarter of these big messages. Its depth has no
noise, unlike a real camera.

Each sensor is its own model, so it can be added or removed on its own. **To add one**, follow
the lidar's blocks in `x500_explorer/model.sdf` and bridge its topic in `sim.launch.py`.
Its transform is published for you. PX4's own models can still be flown, but without our sensors.

### The house

Four rooms in a loop with furniture and no ceiling. The drone starts facing a doorway.
One bookcase is only 1.35 m tall: at the usual height the lidar looks over it, but the drone's feet
would hit it.

The doorways are 1.05 m wide. The x500 is about 63 cm wide, so that leaves 21 cm on each side,
the same as the planned 38 cm drone will have in an 80 cm doorway. Hitting a wall can still
make the drone crash or fly away.

### The two-storey house

```bash
ros2 launch drone_bringup drone.launch.py world:=two_storey
```

A harder test, closer to a real house: two floors, straight stairs 1 m wide, ceilings, windows, a
glass patio door to a fenced garden, and a glass balustrade upstairs. **The glass cannot be seen**,
only its white frame, because real glass is nearly invisible to the lidar and depth camera too.

`drone_description/scripts/make_two_storey.py` writes the world. Change the sizes there, run it, and
launch again.

The drone cannot see the glass, so **mark it before you fly near it**: see [Glass](#glass). Mark the
stairs too, to fly to the other floor: see [Stairs and floors](#stairs-and-floors).

### Checking the sensors

With everything running, on the ground or in flight:

```bash
ros2 run drone_description check_lidar.py
ros2 run drone_description check_camera.py
ros2 run drone_description check_range.py
```

They compare the readings with the true distances in Gazebo, and print `PASS` or `FAIL`.

### Debugging

To restart one module without restarting the simulator, run them in separate terminals:

```bash
ros2 launch drone_bringup drone.launch.py control:=false
ros2 launch drone_bringup control.launch.py log_level:=debug
```

PX4 has no terminal of its own here, so send it commands like this:

```bash
~/PX4-Autopilot/build/px4_sitl_default/bin/px4-commander check
```

The agent's output is only in the log file, under `~/.ros/log`.

`sim.launch.py` sets `NAV_DLL_ACT` to 0, so PX4 arms without a ground station. This is for
simulation only. Never carry it over to a real drone. The same goes for
`UXRCE_DDS_SYNCT` 0, which keeps PX4 on the Gazebo clock. PX4 also resets its saved settings
when `model` changes.

`sim.launch.py` also sets `EKF2_RNG_A_HMAX` to 0, and **the real drone needs this too**. By
default PX4 uses the rangefinder as its height reference in low, slow flight. Flying off the
edge of a table then looks like a sudden climb, and the drone dives.

### Flying without GPS

```bash
ros2 launch drone_bringup drone.launch.py
```

This is the default. PX4 relies on SLAM, optical flow, the rangefinder, the barometer and the compass, as it will
indoors. `EKF2_BARO_NOISE` drops from 3.5 to 0.5, so that PX4 trusts the barometer for height.
With 3.5 the drone flew up to 0.4 m too high and hit the top of a doorway. A real barometer
drifts more than this one, so the real drone will need its own number.

- PX4 also gets its position and heading from SLAM (`EKF2_EV_CTRL` 11), which stops the drift.
  With GPS on, SLAM only watches.
- Optical flow is only a backup (`EKF2_OF_N_MIN` 1.0, `EKF2_OF_N_MAX` 2.0). The simulated flow
  camera averages whatever floor detail it sees, so turning on the spot looks like sliding. With
  PX4's own 0.15 and 0.5, turning over the table moved the drone up to 1.2 m, upset its height,
  and doubled the walls on the map. The real sensor will need its own numbers.
- If SLAM stops, PX4 carries on with optical flow and starts to drift. It held still for 20 s,
  but one turn moved it 0.65 m, so land. **Do not fly over the
  table then**: optical flow fails over its plain top, and the drone has hit walls that way.
- Height comes from our own `drone_height` (see Height). If that stops, PX4 carries on with the
  barometer.
- PX4's hold, mission and return modes need GPS. Offboard flight and landing do not.
- After landing, wait about 10 s for the motors to switch off before taking off again.

## SLAM

`slam_toolbox` builds the map from the lidar, and uses it to correct the drone's position.

```
/scan ─► scan_filter ─┬─► /floor_1/scan_mapping ─► slam_toolbox ─► /floor_1/map ─┐
                      ├─► /floor_2/scan_mapping ─► slam_toolbox ─► /floor_2/map ─┤
                      │                                                          ▼
                      │                                  /map ◄──────────── floor_keeper
                      │                                                          │ /floors
                      └─► /scan_flying ─► scan_matcher ◄─────────────────────────┘
                                               │
                                               ├─► map -> odom
                                               └─► /slam_pose ─► px4_adapter ─► PX4
```

- `scan_filter` (ours) passes scans on only above 0.7 m. The map starts at takeoff. SLAM keeps
  its first scan for good, and one from the ground spoiled the map.
- Scans from above 1.5 m only help to find the position. They see the tops of doorways, which would
  be drawn as walls.
- Each floor has its own `slam_toolbox` and map. `/map` is the one of the floor the drone is on.
- `slam_toolbox` builds the map. It uses a scan about every 0.2 m of movement. Using far more
  scans broke the map.
- `scan_matcher` (ours) fits every third scan onto that map, so the position is updated 10
  times a second, even when hovering. The maths is explained in `drone_slam/matching.py`.
- It also sends `map -> odom`. `slam_toolbox` would let that go out of date when it gets no scans.
  If scans stop fitting the map for 1 s, it is not sent, and the drone stops and holds.
- Between scans, the matcher follows the drone by PX4's speed, never by its position. PX4's position
  jumps when it is corrected, and one wrong match would then push the next one further off.
- `px4_adapter` carries that position forward between matches and passes it to PX4.
- Settings are in `drone_bringup/config/slam.yaml`.

PX4's own position error on a loop of the house, after lining its path up with the truth:

| GPS off | Typical | Largest |
|---|---|---|
| Without SLAM (2 flights) | 0.12 m | 0.33 m |
| With SLAM (1 flight) | 0.02 m | 0.07 m |
| With SLAM, crossing the table twice (3 flights) | 0.02 to 0.03 m | 0.06 to 0.24 m |

Every wall square in the maps from these SLAM flights was within 7.5 cm of something real.

- SLAM corrects x, y and heading, not height. That is what `drone_height` is for.
- The map is a slice at the lidar's height: low furniture, such as the table, is not in it.
- In a long plain corridor nothing shows how far along it the drone is. `scan_matcher` then
  sends nothing, rather than guess.

Restarting the launch starts new maps.

## Height

The rangefinder measures the distance down to whatever is below, and that may be a table. So
`height_tracker` also remembers the level of the surface below:

```
height = level of the surface + distance down to it
```

```
/range and /odom ─► height_tracker ─► /height ─► px4_adapter ─► PX4
```

- When the distance jumps by more than 0.12 m and PX4's vertical speed says the drone did not
  move that much, the surface has changed, not the height. The terminal says, for example,
  `Over something 0.75 m high.`
- Back over the floor it uses the floor's known level, so errors do not add up.
- On marked stairs it knows how high every step is, and compares each reading with the step right below.
- A reading corrects the height by at most 0.2 m/s. Over an edge the readings may slide from one step
  to the next, and the height must not slide along.
- Things lower than 0.12 m count as floor, so the drone rises or sinks with them a little.
- It is only used without GPS, and once SLAM is running, because PX4 takes both in one message.

Tested without GPS, over the table and exploring: on a flight, the height error varied by about
1 cm. It was 12 to 16 cm with the barometer. The error itself is a fixed 1 to 8 cm, because PX4's
zero is not exactly the floor. The drone hovered 1.12 to 1.27 m up, for a target of 1.2 m.

The maths is in `drone_height/track.py`, and settings are in `drone_bringup/config/height.yaml`.
A real rangefinder is noisier. It must also be connected so that ROS gets its readings, not only
the flight controller.

## 3D map

`voxel_mapper` builds a map of 5 cm cubes, called voxels, from the depth camera. The safety
map uses it to avoid things that the lidar misses. In RViz it is the `3D map` display, coloured by height.

```
/camera/depth_image and map -> camera_optical_link ─► voxel_mapper ─┬─► /voxel_grid ─► safety_map
                                                                     └─► /voxels ─► RViz
```

Each voxel has a score: above 0 is solid, below 0 is free, and 0 is not known. Every image votes:

- A pixel's 3D point falls inside the voxel: +3.
- The camera sees past the voxel: -1.
- The voxel is hidden or out of view: no vote.

So one bad reading is outvoted, and a chair that is moved away disappears.

- It uses 5 images per second, up to 4 m away, and only while flying.
- The grid grows by itself, also upwards. The whole test house takes about 13 MB.
- `/voxel_grid` has every solid and free voxel, one bit each. `/voxels` has only the solid ones,
  without those more than 0.9 m above the drone (`show_above`), or RViz would only show the ceiling.
- Height 0 on the map is `base_link` when parked, so the floor is at about -0.2 m. The drone's
  height uses the same zero, so the two agree.
- The camera only sees forwards. After exploring, about a quarter of the walls, furniture and
  floor is still unknown, because the explorer picks its goals for the lidar.
- Glass will show as free, because the camera sees through it.
- If SLAM moves the map, voxels that are already drawn stay where they were.

Compared with the true house, after lining the two up:

| | GPS off (2 flights) | GPS on (2 flights) |
|---|---|---|
| Typical error of a solid voxel | 1.5 cm | 2 cm |
| 95% within | 4 cm | 5 cm |
| Worst | 6 cm | 25 cm |

It takes about 16 ms per image, and under half a processor core on the desktop. It is untried on a
Pi 5. The maths is in `drone_voxels/voxels.py`, and settings are in
`drone_bringup/config/voxels.yaml`.

## Planning

```
/floors and /voxel_grid ─► safety_map ─► /safety_layers ─► planner ─► /path ─► follower
                                                           ▲                 │  ▲
                                                      /goal_pose             │  └─ /scan, /obstacles
                                                                             ▼
                                                                      /cmd_vel_auto ─► px4_adapter
```

### Safety map

`safety_map` makes a map of where the drone can fly **for each height**: every 0.2 m from 0.8 to
2.0 m, sent together as `/safety_layers`. The one for the usual height, 1.2 m, is also sent as
`/safety_map`, for RViz and the explorer. The planner
treats the drone as a point, so walls are grown by the drone's size to make up for it.

| Value | Meaning | In RViz |
|---|---|---|
| -1 | Not seen yet | Dark green-grey |
| 0 | Free, with plenty of room | Grey |
| 1 to 90 | Free, but closer to a wall costs more | Blue to red |
| -2 | Hidden: the camera has not looked at this height yet. Only in `/safety_layers` | |
| 100 | Blocked: too close to a wall or to an unseen place | Pink |

- The drone's centre stays 0.44 m from walls: 0.39 m to the tip of a propeller, plus 0.05 m.
- Beyond 0.9 m from a wall, more distance is no better.
- Checked on two flights: no free square was within 0.42 m of a real wall, and all four rooms
  were joined. The doorways stay open up to a clearance of 0.50 m.
- The maths is in `drone_planning/safety.py`.

The lidar only sees one flat slice, 0.35 m above the feet. So **solid cubes from the 3D map count
as walls too**, if they are level with any part of the drone: from 0.34 m below its middle to
0.25 m above, which includes 0.1 m of extra room.

- What the lidar sees counts as a wall at every height. So the drone never flies over a wardrobe that
  the lidar can see, even where it could.
- At the usual height, and at the drone's own height, it may fly where the camera has not looked: the
  lidar has seen all round. At other heights the camera must have seen that the space is free.
- What the 3D map adds at the drone's own height is published on `/obstacles`, orange in RViz. The follower also stops for it.
- Cubes touching a lidar wall are left out. They are the same wall, seen less sharply, and would
  narrow the doorways.
- Unknown cubes do not block. The drone turns to face the way it flies, so the camera sees what is
  ahead first. It does not see what is beside, behind or straight above.
- Without the 3D map (`voxels:=false`) it only avoids what the lidar sees, and stays near the usual
  height.

Tested with the low bookcase, which the lidar misses. Without the 3D map the drone flew into it. With
it, the drone's centre stayed 0.49 m or more away, with GPS on and off. It also went round a lamp
hanging just above the lidar's view, flew over the bookcase at 1.9 m, and refused a doorway that was
too low for it.

### Routes

Take off, press **2D Goal Pose** in RViz, then click the map and drag to set the direction.
The route is drawn in green and published on `/path`, and **the drone sets off at once**.

`planner` uses A* to find the cheapest route through the stack of safety maps, going over or under
things where that is cheaper. Then it replaces the small zigzags with straight lines. How A* works is explained in `drone_planning/astar.py`.

- **To choose a height in RViz, use the goal handle.** It appears in front of the drone after takeoff.
  Drag the square to move it, the blue arrows to change its height, and the ring to turn it. Click
  the ball to fly there. Green is free, yellow has not been looked at yet, and red cannot be flown
  to. Right-click it to bring it back to the drone.
- The "2D Goal Pose" button has no height, so it uses `click_height`. To change that:
  `ros2 param set /planner click_height 1.8`
- A metre up or down costs as much as 2 m along (`climb_price`).
- If there is a way through places it has seen, it takes that. If not, it plans through hidden space
  but flies only the part before it. From there it sees more, and plans again.
- If the way is right above or below, or too close for the camera, it first flies to a spot from
  where it can see it, and looks for a second (`drone_planning/look.py`). So a change of height can
  start with the drone flying a few metres away and back. That takes longer in a new place.
- Unseen places are never crossed. A goal there is remembered, and gets a route once the drone
  has seen enough.
- The route is planned again with every new map, about once a second.
- If there is no route, the terminal says why: not seen yet, too close to a wall, or no way
  through.
- `wall_penalty` sets how far out of its way it goes to avoid walls. 0 is the shortest route.

Tested in 3D: a low wall right across a room (it flew over, at least 0.17 m below its feet), a hanging
beam (it flew under, 0.25 m above the lidar), and goals at 1.0 and 1.8 m. Planning usually takes about
30 ms, and up to 0.4 s, on the desktop.

Tested in the house, on one flat map: routes of 1 to 10 m took 10 to 80 ms, and passed doorways about 0.50 m
from each side, out of 0.52 m.

### Following the route

`follower` flies the route and turns to the direction you dragged. **To take over, press any
key in the keyboard terminal.** That drops the route until you set a new goal.

- It aims at a point up to 0.6 m ahead on the route, but only one it can fly straight to. That
  rounds off corners without cutting through walls.
- It climbs and sinks at up to 0.3 m/s, and slows down along the way to stay on a slanted line.
- The lidar and `/obstacles` are flat. Straight up or down, only the safety maps protect it.
- It flies at 0.6 m/s in open space, and slows to 0.25 m/s next to walls and in doorways.
- It checks the live lidar as well as the map, both the way it wants to go and the way it is
  really moving. So it stops for things that are not on the map.
- It stops and holds if there is no route, if its position or the lidar is more than 0.5 s old,
  or if something is in the way. The terminal says which, and it carries on when that clears.
- If it waits more than 2 s for a route or for the way to clear, it slowly turns once on the
  spot. SLAM only adds to the map when the drone moves or turns, so this can reveal a way on.
- It ignores goals set before takeoff.

The maths is in `drone_planning/follow.py`.

**Limits:** the drone only avoids things the lidar misses once the camera has seen them. If there is still no way on after looking around, it holds until you
set another goal or the map changes.

Tested in the house: a tour of all four rooms, with GPS on and off, never came closer than 0.44 m
to a wall (the propellers reach 0.39 m). It flew around a new pillar without touching it.

Settings for all three are in `drone_bringup/config/planning.yaml`.

## Glass

The lidar and the depth camera look straight through glass. So you mark it by hand, and the drone
treats it as a wall, at every height.

1. Take off, and press **Add glass** in the Drone panel in RViz. A blue pane appears 2 m in front of
   the drone.
2. Drag the two balls at its top to the two ends of the window or door. The orange line on the map
   shows where the glass meets the floor. It should run from wall to wall.
3. Right-click the pane to delete it.

```
"Add glass" and your drags ─► glass_marker ─► /glass ─┬─► safety_map ─► planner and follower
                                   │                  └─► explorer
                                   └─► ~/.ros/glass_<world>.yaml
```

- **Mark all the glass before you press Explore.** The drone cannot warn you about a pane you missed.
- The panes are saved for each `world`, and come back at the next launch. But they are places on the
  map, and the map starts where the drone takes off. **So always take off from the same place, facing
  the same way,** and check that the panes line up before you fly.
- Even then they can be about 0.2 m off, because the drone drifts a little while it takes off. So each
  pane counts as 0.2 m thicker on both sides, and longer at both ends (`GLASS_MARGIN` in
  `drone_planning/grid.py`). The drone stays about 0.65 m away from the pane you marked.
- Only move a pane while the drone is not close to it: the change counts as soon as you let go.
- What the lidar sees through marked glass, such as the garden, is not explored.
- The keyboard ignores glass, like all other obstacles.

## Stairs and floors

Each floor has its own map. You mark the stairs by hand, and they tell the drone where it may fly
from one floor to the other, and how high the next floor is.

1. Fly to where the camera sees the stairs, facing them, and press **Add stairs** in the Drone panel.
   A ramp appears in front of the drone, with a ball on a pole at each end.
2. **Orange** means that the drone has found the steps and put the ramp on them. You are done.
3. **Grey** means that it has not. Turn the drone so that it sees the steps, or drag the two balls to
   put the ramp roughly over them: 0.3 m off is fine. When you let go, the ramp jumps onto the steps.
4. Press **Use stairs** to fly to the other floor, and again to come back. Or right-click the ramp.

The drone needs the stairs to be as wide as `width` in `drone_bringup/config/floors.yaml` (1 m), and
the next floor to be about `new_rise` (2.7 m) higher. The arrows at the top ball change that height.

Once both floors have a map, you can also fly from any room to a room on the other floor: drag the
goal handle up or down to that floor and click it.

```
"Add stairs", /voxel_grid  ─► stairs_marker ─► /stairs ─┬─► safety_map: the way between floors
                                    │                    └─► floor_keeper: how high each floor is
                                    └─► ~/.ros/stairs_<world>.yaml
```

- **The lane.** `safety_map` puts the layers of all floors in one stack, with everything between two
  floors blocked, except a narrow lane 1.2 m above the stairs. So A* plans across floors like
  anywhere else (`drone_planning/lane.py`).
- **Finding the steps** (`drone_floors/steps.py`). The front of each step is a small upright face in the
  3D map. Those are evenly spaced, so two of them tell where all the others should be. The drone counts
  how many really are there, and gets the direction from their sides.
- **It climbs along the steps**, not before them, because the edge of the next floor hangs there.
- **In the lane it trusts the marked stairs, not the safety map**, because they leave only 11 cm on each
  side. It still stops for what the lidar or camera sees in the way, and never turns on the spot there.
  If it cannot find the steps, "Use it as drawn" in the ramp's menu makes it trust you instead. Then the
  ramp must be within 5 cm.
- **The sides of the stairs count as walls**, and so does the edge above the first step upstairs. So
  there is no need to mark a glass railing there. Other glass upstairs you mark as usual, while the
  drone is upstairs: a pane belongs to the floor it was added on.
- **Which floor** follows from the height (`drone_floors/floors.py`). Halfway up the drone is between
  floors, where no map fits. There the scan matcher fits each scan onto the last few scans.
- **The height** comes from the known height of the step below, so errors do not add up.
- **Explore stays on the floor it is on.** To see the whole house: Explore, Use stairs, Explore.
- Stairs are saved for each `world`. The map can be 0.2 m off from last time, so they start grey and
  jump onto the steps once the drone sees them.
- Always take off on the lowest floor. Going down below the first floor does not work.
- Only straight stairs. For stairs with a turn, or a third floor, the parts are there (`max_floors`,
  and more than one ramp), but this has not been tested.

Tested in the two-storey house, with ramps placed 10 to 20 cm off, without GPS unless it says so:

| | |
|---|---|
| Ramp, once on the steps | within 3 cm at the bottom of the stairs |
| Up / down | 25 to 26 s / 21 to 22 s, without stops |
| Stopping for 6 s, three times up and twice down | it holds its place, within 0.3 m along the stairs |
| Closest to anything, from the drone's middle | 0.43 m, and the propellers reach 0.39 m |
| Position and height error | at most 6 cm and 2 cm |
| With GPS | 0.41 m, height at most 8 cm off. The heading on the map was once 17 degrees off for a moment |

The heading with GPS is not solved yet.

## Exploring

Take off, wait until the drone hovers, then press **Explore** in RViz or call `/explore`. It flies through the house until
nothing is left to see, and then flies back to where it started exploring. It does not land.

It works in two parts: first **the rooms**, with the lidar at one height, and then **the gaps**, with
the camera from any height. `fill_gaps: false` in the settings stops after the rooms.

**To stop it, set a goal, press Land, or press any key in the keyboard terminal.**

```
/map, /safety_layers and /voxel_grid ─► explorer ─► /goal_pose ─► planner ─► follower
         ▲                                                      │
         └──────────── the drone moves and sees more ◄──────────┘
```

`explorer` does what you do when you click goals, so the planner and follower do not know the
difference.

### The rooms

Each new map:

1. It finds the **edges**: lines of free floor next to unseen places. RViz shows them in yellow,
   and the best one in orange.
2. It works out what flying to each edge would really cost, with the same costs as the planner.
3. It goes to the best one: a long edge for a short flight. Edges over 1.5 m are cut into pieces,
   so a doorway close by is not judged by the far end of the same edge. It looks past an edge from the
   closest place with a clear view.
4. It keeps that goal until the edge has been seen, so it does not keep changing its mind.
   If it gets nowhere for 10 s, it gives up on that edge.

How it chooses is explained in `drone_exploration/edges.py`. Settings are in
`drone_bringup/config/exploration.yaml`. Raise `shortest_edge` to skip small corners behind
furniture and finish sooner.

### The gaps

A **gap** is a cube the camera has not seen, right next to one it knows is free. RViz shows them in
purple, and the view it chose as an orange arrow.

1. It takes places all over the free space, at each height, and works out which gaps the camera would
   see from there in each direction. Nothing may be in the way.
2. It goes to the view with the most gaps for its cost, looks for a second, and chooses again.
3. Gaps that still cannot be seen from there are not tried again. It is done when no view shows
   more than 200 gaps (`fewest_gaps`).

How it chooses is explained in `drone_exploration/gaps.py`.

Tested in the house. "Complete" is the share of all real surfaces that are in the 3D map, to within
10 cm:

| | Rooms only | With the gaps |
|---|---|---|
| Complete, GPS off | 72% | 99% |
| Complete, GPS on | 64% | 99% |
| Time | 30 to 45 s | 3.5 to 5 min |

The drone stayed at least 0.43 m from walls (the propellers reach 0.39 m), and at least 0.22 m above
furniture.

### Results for the rooms

Tested in the house with four explorations, three with GPS off and one with it on:

- All four saw the whole floor at the lidar's height, about 73 m2, in 39 to 75 s.
- The drone never came closer than 0.40 m to a wall (the propellers reach 0.39 m). Walls on the
  maps were within 5 cm.

**Limits:** it always takes the best edge right now and does not plan a whole tour, so it sometimes
flies back through rooms. Choosing a view takes 1 to 3 s on the desktop, and the drone hovers meanwhile.

## Frames

```
map ──► odom ─┬► base_link ─┬► lidar_link
   SLAM       │             ├► camera_link ──► camera_optical_link
              │             ├► flow_link
              │             └► lidar_sensor_link  (rangefinder)
              └► base_footprint
```

- `map -> odom` is the correction from `scan_matcher`, and zero until its first match. With `slam:=false` it is fixed at zero.
- `odom -> base_link` is PX4's position estimate. Without SLAM or GPS it drifts.
- `base_footprint` is `base_link` without height or tilt, because SLAM works in 2D.
- `base_link -> <sensor>_link` is read from the drone's model file.
- `camera_optical_link` uses the ROS image axes: x right, y down, z forward.
- Everything uses ROS conventions: x forward, y left, z up. PX4's north-east-down is
  converted in `px4_adapter/frames.py`, and nowhere else.

## px4_adapter

Turns simple ROS commands into PX4 offboard control, and PX4's estimate into odometry.

| Name | Type | Purpose |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Body-frame velocity: x forward, y left, z up. From a person |
| `/cmd_vel_auto` | `geometry_msgs/Twist` | The same from our own nodes. Ignored while `/cmd_vel` is in use |
| `/flying` | `std_msgs/Bool` | Published: true while it follows velocity commands |
| `/slam_pose` | `geometry_msgs/PoseStamped` | Position from SLAM, passed on to PX4 |
| `/height` | `geometry_msgs/PointStamped` | Height from `drone_height`, passed on to PX4 |
| `/takeoff` | `std_srvs/Trigger` | Arm and climb to `takeoff_height` |
| `/land` | `std_srvs/Trigger` | Land at the current position |
| `/odom` | `nav_msgs/Odometry` | Published at about 40 Hz, with the `odom -> base_link` and `base_footprint` transforms |

| Parameter | Default | Meaning |
|---|---|---|
| `takeoff_height` | 1.2 m | Height to climb to. Leaves room for the lidar under a 2 m doorway |
| `min_height`, `max_height` | 0.5 m, 5.0 m | Height limits while flying |
| `max_speed`, `max_climb` | 1.0 m/s, 0.5 m/s | Speed limits |
| `max_yaw_rate` | 1.0 rad/s | Turn rate limit |
| `cmd_timeout` | 1.0 s | Hover if no command arrives for this long |

With no command, the drone slows down and then holds its spot.

If a takeoff fails, the adapter logs why PX4 refused to arm.

## Branches

`main` always works. Each piece is built on its own `feature/...` branch and merged once
it has been tested in simulation.
