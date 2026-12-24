# IGO Ackermann controller for Nav2 Jazzy

The `igo_nav2_controller::IGOController` plugin runs on the CPU. It follows a
Nav2 path by optimizing speed and curvature for an Ackermann vehicle.

## Install with APT

Use Ubuntu 24.04 (amd64 or arm64) with the [ROS 2 Jazzy package repository](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
configured. In a fresh Bash shell, install the package and check that pluginlib
can load the controller.

```bash
sudo apt update
sudo apt install ros-jazzy-igo-nav2-controller
source /opt/ros/jazzy/setup.bash
ros2 run igo_nav2_controller igo_nav2_plugin_load_check
```

The check prints `{"plugin_loaded":true,"hardware_motion":false}` on success.
To use the controller in Nav2, merge the [controller parameters](config/controller_server.yaml)
into your existing configuration. See the [integration contract](#integration-contract).

[ROS Index](https://index.ros.org/p/igo_nav2_controller/) · [Jazzy release 0.1.0-1](https://github.com/ros/rosdistro/pull/56212) · [Debian packages](https://repo.ros2.org/ubuntu/main/pool/main/r/ros-jazzy-igo-nav2-controller/) · [中文安装指南](https://github.com/Doribelove/IGO_planner/blob/main/docs/ROS2_JAZZY.md)

## IGO in motion · Slalom and narrow passage

[![Watch the Ackermann sweeper navigate staggered crates and a narrow passage](docs/media/igo-slalom-poster.jpg)](https://doribelove.github.io/projects/#igo-video)

[▶ Watch the simulation · 48 s](https://doribelove.github.io/projects/#igo-video) · [MP4 · 1080p](https://doribelove.github.io/media/igo-slalom.mp4)

This closed-loop simulation runs the [Jazzy controller core](core) for 389 control cycles. The vehicle travels 25.94 m, weaving around three staggered crates, turning left 90° and passing through a 1.60 m opening. At 0:16, the video shows four rounds of trajectory sampling near the second crate.

## Build and test from source

For development, start in a fresh shell at the root of the `ros2-jazzy` branch
with Jazzy, rosdep and colcon installed. The [main branch](https://github.com/Doribelove/IGO_planner/tree/main)
contains the ROS 1 Noetic package.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths . --ignore-src --rosdistro jazzy -y
colcon build --paths . --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --paths . --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose
ros2 run igo_nav2_controller igo_nav2_plugin_load_check
python3 scripts/controller_server_smoke.py --domain 198 --output /tmp/igo-smoke-new
```

The smoke test must use an unused ROS domain that is different from any live
robot domain. The output directory must be new or empty. It launches only a
synthetic plant, TF/odometry, sensor-free costmap and the real ControllerServer.
It does not launch a chassis driver. Localhost discovery is not absolute
network isolation.

## Integration contract

Merge `config/controller_server.yaml` into the robot's existing Nav2 settings;
it is a controller fragment, not complete robot bringup. Preserve localization,
planner, costmaps and the real chassis configuration.

- Output angular.z is yaw rate, not steering angle; no in-place rotation.
- Pose, footprint, base frame and Twist must share the Ackermann reference
  point, normally the rear-axle center. No lever-arm correction is performed.
- The server-supplied body-frame Twist is the velocity feedback; the plugin
  does not subscribe to a second odometry stream.
- Only finite XY/yaw projection is used, not 3D clearance or terrain planning.
- A padded, ordered convex footprint is captured during configure; runtime
  footprint/radius/padding changes require cleanup/configure. Startup read-only
  parameter values require restarting the node with new overrides.
- Standard Nav2 GoalChecker owns goal completion; its tolerances guide braking.
  Use a suitable stopped-goal checker and preserve low-speed odometry feedback.
- Jazzy zero speed-limit sentinel restores original limits; it does not command
  a stop. Lower limits are applied before collision-checked optimization and
  cannot remove physical momentum instantaneously.
- Cancel uses a checked braking rollout. Invalid paths/TF/unsafe controls raise
  specific Nav2 exceptions. There is no unvalidated emergency command fallback.
- The core models a local static costmap snapshot, not future obstacle motion.
  Actual emergency stop and certified safety remain the robot system's job.

## Tests and release history

The [validation report](docs/VALIDATION.md) covers plugin loading, core
scenarios and ControllerServer tests for forward motion, reverse motion and
cancellation. See the [test logs](test/results/2026-11-10/), [Jazzy CI](https://github.com/Doribelove/IGO_planner/actions/workflows/nav2-jazzy.yml?query=branch%3Aros2-jazzy)
and [release checklist](docs/RELEASE_CHECKLIST.md).

The bundled optimizer and geometry tests originate from
[commit `d167b4a5`](https://github.com/Doribelove/IGO_planner/commit/d167b4a571a7355c460ec92260a7789414920462).
[Core provenance](CORE_PROVENANCE.json) · [BSD-3-Clause license](LICENSE) · [Report an issue](https://github.com/Doribelove/IGO_planner/issues)
