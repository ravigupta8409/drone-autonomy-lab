# Companion computer image: ROS 2 Jazzy runtime + the workspace you built on the laptop.
# Built by deploy.sh, which first copies ~/drone/ros2_px4_ws/install next to this file.
FROM ros:jazzy-ros-base

# procps: pkill/ps for the failure tests; iproute2: tc for the bad-link test
RUN apt-get update && apt-get install -y --no-install-recommends procps iproute2 \
    && rm -rf /var/lib/apt/lists/*

COPY install /opt/drone_ws/install
RUN echo 'source /opt/drone_ws/install/setup.bash' >> /root/.bashrc

# Source ROS + the workspace, then run whatever command compose gives us.
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.bash && source /opt/drone_ws/install/setup.bash && exec \"$@\"", "--"]
CMD ["ros2", "launch", "drone_offboard", "companion.launch.py"]
