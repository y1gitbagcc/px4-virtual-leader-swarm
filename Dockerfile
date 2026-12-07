# Distributed virtual-leader swarm in PX4 SITL (headless Gazebo). See docs/DOCKER.md.
#   docker build -t vl-swarm .
#   docker run --rm -it -p 127.0.0.1:8080:8080 vl-swarm        # web UI on http://localhost:8080
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends sudo git curl unzip ca-certificates \
    && rm -rf /var/lib/apt/lists/* \
    && (userdel -r ubuntu 2>/dev/null || true) \
    && useradd -m -s /bin/bash -u 1000 swarm \
    && echo 'swarm ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/swarm

USER swarm
WORKDIR /home/swarm/swarm_ws
# install_deps.sh puts the zenoh bridge here
ENV PATH=/home/swarm/.local/bin:$PATH

# Heavy, rarely changing part: PX4 SITL build, px4_msgs, XRCE agent, zenoh bridge
COPY --chown=swarm:swarm install_deps.sh .
RUN SKIP_BUILD=1 ./install_deps.sh \
    && sudo rm -rf /var/lib/apt/lists/* "$HOME/.cache" \
    && rm -rf "$HOME/uav_ws/build" "$HOME/uav_ws/log" "$HOME/PX4-Autopilot/.git/modules"

# This repository (WORKDIR is created as root by some builders; colcon needs to write there)
RUN sudo chown swarm:swarm /home/swarm/swarm_ws
COPY --chown=swarm:swarm . .
RUN . /opt/ros/jazzy/setup.sh && . "$HOME/uav_ws/install/setup.sh" \
    && colcon build --packages-select swarm_msgs swarm --event-handlers console_direct- \
    && rm -rf build log

ENV HEADLESS=1 GUI_OPEN=0 GUI_HOST=0.0.0.0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
EXPOSE 8080
ENTRYPOINT ["/home/swarm/swarm_ws/docker-entrypoint.sh"]
CMD ["ros2", "run", "swarm", "sitl_swarm.sh"]
