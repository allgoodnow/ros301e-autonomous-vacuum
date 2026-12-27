# Autonomous Home Vacuum · ROS 301E HW II

The `hw2` branch adds a wheel-free Gazebo model, direct velocity control, lidar, a switchable camera and an odometry-based TF tree to [HW I](docs/HW1.md). The six original grid nodes still supply the floor service, status and cleaning actions. Keyboard commands drive the Gazebo body. The grid planner retains its own command and sensor topics.

## Environment and build

Target versions are Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8), Python 3.12 and C++17. Use Jazzy releases of ros_gz, xacro, robot_state_publisher, tf2, RViz2, rosbag2, rqt_graph, rqt_plot and teleop_twist_keyboard with speed/turn parameters. The full manifests are in src. xterm supplies the keyboard node with its own terminal. For Fedora with Distrobox, run the following in the shared home directory.

```bash
distrobox enter ubuntu-24-04
cd ~/vacuum_ws
source /opt/ros/jazzy/setup.bash
# On a fresh installation with rosdep initialized
rosdep install --from-paths src --ignore-src -r -y
colcon build --build-base build/hw2 --install-base install/hw2 --packages-up-to smart_vacuum_gazebo
source install/hw2/setup.bash
colcon test --build-base build/hw2 --install-base install/hw2 --packages-select smart_vacuum_gazebo --return-code-on-test-failure
colcon test-result --test-result-base build/hw2 --verbose
```

Alternatively, `bash run_hw2.sh` from the hw2 workspace enters the course Distrobox if necessary, offers to install missing packages, builds, tests and starts the V3 settings below. Pass `--build-only` to stop after testing. In every additional Ubuntu terminal, run `cd ~/vacuum_ws && source install/hw2/setup.bash`.

## Live simulation

```bash
ros2 launch smart_vacuum_gazebo sim.launch.py speed:=0.3 turn:=1.2
```

| Argument | Default | Purpose |
|---|---|---|
| use_camera | true | Include both camera frames, the sensor and the image and calibration bridges |
| rviz | true | Start RViz with odom as its fixed frame |
| speed | 0.2 | Initial translation speed in m/s |
| turn | 0.8 | Initial yaw rate in rad/s |
| gui | true | Show Gazebo's GUI. False selects server-only rendering |
| teleop | true | Start the xterm keyboard window |
| replay | false | Start only the robot description, fixed transforms and optional RViz |

The vacuum spawns at (10, −5, 0.5) m. Double-click **vacuum** in the Gazebo entity tree to center it. Put a box near (11.5, −5) in front of the blue camera and place two other objects within 8 m. Wait for the body and objects to settle. RViz follows the vacuum in an odom-fixed grid. Amber points are scan returns.

Focus **Vacuum-teleop** and use a US keyboard layout. Press **k** to stop between movements. A key release alone does not issue a stop.

| Key | Motion | Nonzero Twist component |
|---|---|---|
| i | Forward | linear.x = +speed |
| , | Backward | linear.x = −speed |
| Shift + j | Strafe left | linear.y = +speed |
| Shift + l | Strafe right | linear.y = −speed |
| j | Turn left | angular.z = +turn |
| l | Turn right | angular.z = −turn |

## Topics and verification

`python3 tools/check_live.py` listens for the clock, scan, camera, odometry, matching TF timestamps, status, floor service and cleaning action. Add `--no-camera` for a lidar-only run. The launcher script starts this check automatically. It sends no motion commands.

```bash
ros2 run tf2_tools view_frames --ros-args -p use_sim_time:=true
ros2 run tf2_ros tf2_echo odom laser_link --ros-args -p use_sim_time:=true
ros2 param get /teleop_twist_keyboard speed
ros2 param get /teleop_twist_keyboard turn
ros2 topic echo /cmd_vel
rqt_plot /cmd_vel/linear/x /odom/twist/twist/linear/x /cmd_vel/linear/y /odom/twist/twist/linear/y /cmd_vel/angular/z /odom/twist/twist/angular/z
rqt_graph
```

In rqt_graph choose **Nodes/Topics (all)**. The grid driver and SLAM transforms go to /vacuum/grid/tf. The live /tf has one writer for odom → base_footprint. In sim.launch.py, the existing map loader exposes the HW II service type. The HW I standalone launch keeps its original type.

```bash
ros2 topic hz /vacuum/status
ros2 service call /vacuum/set_floor_level smart_vacuum_interfaces/srv/SetFloorLevel "{floor_id: Floor_1}"
ros2 action send_goal /vacuum/run_task autonomous_vacuum_interfaces/action/VacuumTask "{mode: CLEAN_EXISTING_MAP, power_mode: STANDARD}" --feedback
```

To run the original grid system alone, stop the simulation and use `ros2 launch autonomous_vacuum_nodes vacuum.launch.xml rviz:=true`. Its arguments are rviz (default false), initial_battery_percent (100.0) and dustbin_capacity_cells (35).

## Recording and replay

Record during the live run for about 30 s. Stop the recorder with Ctrl+C, then shut down the entire live launch. Start the replay view before playing the bag in another sourced terminal. Use the same use_camera setting as the recording.

```bash
ros2 bag record -o hw2_run /scan /odom /tf /cmd_vel
# After stopping the live run
ros2 launch smart_vacuum_gazebo sim.launch.py replay:=true
# In another terminal
ros2 bag play hw2_run --clock
```

The player supplies /clock and the recorded dynamic /tf. The description publisher recreates /tf_static, which was omitted from the recording. The image display is hidden because this bag contains no video.

## Screenshots and screencast

<!-- evidence:start -->
Screencast pending. The V1 screenshots show the laser returns. The objects are outside the camera view.

![V1-01](docs/evidence/V1-01.png)

The box gives a straight corner in the scan. The cylinder and sphere give two curved sections.

![V1-02](docs/evidence/V1-02.png)

The scan changed after I moved the objects. The camera still shows only the floor and sky.

![V2-01](docs/evidence/V2-01.png)

TF tree from view_frames. Odometry updates at 50 Hz.

![V2-02](docs/evidence/V2-02.png)

Initial pose of laser_link in odom.

![V2-03](docs/evidence/V2-03.png)

Second pose after driving and turning.

![V3-01](docs/evidence/V3-01.png)

Keyboard parameters at launch.

![V3-02](docs/evidence/V3-02.png)

Twist messages for all six motions.

![V3-03](docs/evidence/V3-03.png)

Forward (i).

![V3-04](docs/evidence/V3-04.png)

Backward (comma).

![V3-05](docs/evidence/V3-05.png)

Left (Shift + j).

![V3-06](docs/evidence/V3-06.png)

Right (Shift + l).

![V3-07](docs/evidence/V3-07.png)

Turn left (j).

![V3-08](docs/evidence/V3-08.png)

Turn right (l).

![V3-09](docs/evidence/V3-09.png)

The rqt_plot window captured about one second at the end of the test.

![V3-10](docs/evidence/V3-10.png)

Velocity comparison from the separate V5 recording. The measured speeds follow the commands.

![V4-01](docs/evidence/V4-01.png)

System graph from rqt_graph with Nodes/Topics (all) selected.

![V5-01](docs/evidence/V5-01.png)

First playback view. The box appears below the robot in the scan.

![V5-02](docs/evidence/V5-02.png)

Second playback view. The box is now to the left of the robot.
<!-- evidence:end -->

To assemble the report on Fedora, put PNG captures in `docs/evidence/` with names such as `V1-01.png`, `V1-02.png` and `V2-01.png`. Add a matching .txt file for each caption. Put the video URL in `docs/evidence/video.txt` or save the clip as `docs/evidence/demo.mp4`. Run `python3 tools/report.py` with Pycairo installed. It writes ROS301E_HW2.pdf and updates the media section of this README. Inspect the assembled pages before submission.
