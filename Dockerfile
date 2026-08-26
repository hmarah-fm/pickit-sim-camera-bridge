FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]

# Install pcl_ros and other dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-pcl-ros \
    ros-jazzy-ros2cli \
    ros-jazzy-ros2launch \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-sensor-msgs \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-pip \
    && rm -rf /var/lib/apt/lists/* && \
    source /opt/ros/jazzy/setup.bash && \
    command -v ros2

# Install open3d via pip
# Create missing RECORD file for system psutil so pip can upgrade it for open3d
RUN touch $(python3 -c "import psutil; import os; print(os.path.join(os.path.dirname(psutil.__file__) + '-' + psutil.__version__ + '.dist-info', 'RECORD'))" 2>/dev/null || echo /usr/lib/python3/dist-packages/psutil-5.9.8.dist-info/RECORD) && \
    pip3 install --no-cache-dir --break-system-packages open3d

# Install sensor_msgs_py
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-sensor-msgs-py \
    && rm -rf /var/lib/apt/lists/*

# Build ROS 2 custom messages workspace
WORKDIR /ros2_ws
COPY ros2_src src/

RUN source /opt/ros/jazzy/setup.bash && \
    colcon build

# Setup entrypoint to source workspaces
RUN echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> ~/.bashrc

WORKDIR /workspace

CMD ["bash"]
