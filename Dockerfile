# DeoNav: full environment (Python + ROS 2 Jazzy + Gazebo Harmonic + Nav2).
# NOT TESTED by the authors at the time of writing (Docker was not available on the development machine):
# the versions follow the ones used for the experiments (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic).
#
#   docker build -t deonav .
#   docker run --rm -it deonav                                  # shell, 2D experiments from the cached answers
#   docker run --rm -it -e OPENROUTER_API_KEY deonav            # only if you want NEW language-model calls
# Gazebo with a window (Linux, X11):
#   xhost +local:docker
#   docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix --device /dev/dri deonav
FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-venv python3-colcon-common-extensions graphviz ffmpeg git \
        ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
        ros-jazzy-rviz2 ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /deonav
COPY requirements.txt .
# the virtual environment sees the ROS 2 Python packages (rclpy) and adds clingo, pyrobosim, rdflib, ...
RUN python3 -m venv --system-site-packages /opt/venv && /opt/venv/bin/pip install --no-cache-dir -r requirements.txt
ENV PATH="/opt/venv/bin:${PATH}"

COPY . .
# build the ROS 2 workspace with the system Python (not the venv), as the Gazebo README explains
RUN bash -c "source /opt/ros/jazzy/setup.bash && cd Gazebo-jazzy_ROS2_3D-Env && \
    PATH=/usr/bin:\$PATH colcon build --symlink-install --packages-select deonav_gazebo"

# no API key in the image: pass it at run time with -e OPENROUTER_API_KEY
CMD ["bash", "-c", "source /opt/ros/jazzy/setup.bash && source Gazebo-jazzy_ROS2_3D-Env/install/setup.bash && exec bash"]
