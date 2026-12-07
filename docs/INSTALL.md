# Installation

Tested on Ubuntu 24.04, ROS 2 Jazzy, PX4-Autopilot v1.18 SITL, Gazebo (`gz sim` 8),
`zenoh-bridge-ros2dds` 1.10.2.

## Quick path

With ROS 2 Jazzy installed, `./install_deps.sh` in the repository root performs steps 2–5 below (PX4 at a pinned commit,
matching `px4_msgs`, Micro XRCE-DDS Agent, zenoh bridge, build and tests). It was assembled from the versions the author
runs and its dependency steps have only been run inside the Docker build, not on a clean desktop install, so treat the manual steps as the reference.

A container recipe with the same steps is described in [DOCKER.md](DOCKER.md).

## 1. ROS 2 Jazzy

Follow the [official guide](https://docs.ros.org/en/jazzy/Installation.html), then install `colcon`.

## 2. PX4-Autopilot (SITL)

```bash
git clone https://github.com/PX4/PX4-Autopilot.git --recursive ~/PX4-Autopilot
cd ~/PX4-Autopilot && bash ./Tools/setup/ubuntu.sh
make px4_sitl gz_x500       # builds build/px4_sitl_default (stop it after it starts)
```

`sitl_swarm.sh` expects `~/PX4-Autopilot/build/px4_sitl_default` (override with `PX4_DIR=<PX4-Autopilot dir>`).
It starts its own PX4 instances; it only needs the build output.

## 3. px4_msgs and the Micro XRCE-DDS Agent

Build `px4_msgs` (matching your PX4 version) and the agent in a workspace, e.g. `~/uav_ws`:

```bash
mkdir -p ~/uav_ws/src && cd ~/uav_ws/src
git clone https://github.com/PX4/px4_msgs.git            # use the branch/tag matching your PX4
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd .. && colcon build
```

`MicroXRCEAgent` must be on `PATH` after sourcing that workspace, or set `XRCE_AGENT=<path>`.

The topic names in the follower node (`/fmu/out/vehicle_local_position_v1`, `vehicle_status_v4`,
`battery_status_v1`) follow PX4 v1.18 message versions; they can be changed with node parameters
(`local_position_topic`, `vehicle_status_topic`, `battery_status_topic`).

## 4. Zenoh bridge

Download `zenoh-bridge-ros2dds` (v1.10.x) from <https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases>
and put the binary on `PATH`.

## 5. Build this workspace

```bash
source /opt/ros/jazzy/setup.bash
source ~/uav_ws/install/setup.bash
cd <this repository>
colcon build --packages-select swarm_msgs swarm
source install/setup.bash
colcon test --packages-select swarm && colcon test-result --verbose
```

## 6. Run

```bash
ros2 run swarm sitl_swarm.sh          # web UI: http://localhost:8080
```

### Notes

* Each drone runs in its own `ROS_DOMAIN_ID` (`10 + id`, the GUI uses 10); the machine needs a network
  interface for DDS discovery (`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` is set by the script). If the interface
  goes down while the simulation runs, the drones lose PX4 data and the failsafe lands them.
* Gazebo runs in its own transport partition (`GZ_PARTITION=swarm_sim`) so it does not mix with other
  Gazebo instances on the machine. To open the Gazebo GUI for it: `GZ_PARTITION=swarm_sim gz sim -g`.
* Drone IDs are 1–90 (ROS domain `10 + id` must stay ≤ 100).
