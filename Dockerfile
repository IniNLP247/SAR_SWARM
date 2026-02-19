# ==========================================
# 1. Base Image
# ==========================================
FROM osrf/ros:jazzy-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

# ==========================================
# 2. Nvidia GPU Support
# ==========================================
ENV NVIDIA_VISIBLE_DEVICES=${NVIDIA_VISIBLE_DEVICES:-all}
ENV NVIDIA_DRIVER_CAPABILITIES=${NVIDIA_DRIVER_CAPABILITIES:+$NVIDIA_DRIVER_CAPABILITIES,}graphics
ENV QT_X11_NO_MITSHM=1

# ==========================================
# 3. Install System Dependencies
# ==========================================
RUN apt-get update && apt-get install -y \
    ros-jazzy-ros-gz \
    ros-jazzy-xacro \
    ros-jazzy-cv-bridge \
    ros-jazzy-image-transport \
    ros-jazzy-teleop-twist-keyboard \
    python3-pip \
    python3-colcon-common-extensions \
    wget \
    nano \
    git \
    && rm -rf /var/lib/apt/lists/*

# ==========================================
# 4. Install Python Libraries (YOLO)
# ==========================================
RUN pip3 install --break-system-packages --ignore-installed numpy \
    opencv-python 

# ==========================================
# 5. Workspace Setup
# ==========================================
WORKDIR /home/inigo/ros2_ws
RUN mkdir -p /home/inigo/ros2_ws/src

# ==========================================
# 6. Auto-source ROS
# ==========================================
RUN echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc


#Colored PS1 prompt
RUN echo "export PS1='[\[\033[01;32m\]SAR-SWARM-2026\[\033[00m\]]:\[\033[01;34m\]\w\[\033[00m\]\$ '" >> ~/.bashrc

ENTRYPOINT ["/bin/bash"]
