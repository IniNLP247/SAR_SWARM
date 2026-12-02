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
ENV NVIDIA_DRIVER_CAPABILITIES=all
ENV QT_X11_NO_MITSHM=1
ENV PATH=/usr/local/cuda/bin:${PATH}
ENV LD_LIBRARY_PATH=/usr/local/cuda/lib64:${LD_LIBRARY_PATH}

#(2.1) --- Install Micro XRCE-DDS Agent ---
RUN git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/Micro-XRCE-DDS-Agent && \
    cd /tmp/Micro-XRCE-DDS-Agent && \
    mkdir build && cd build && \
    cmake .. && \
    make -j$(nproc) && \
    make install && \
    ldconfig /usr/local/lib/

# =========================================
# 2.2 enabling universe repositories
#=====================================================================================================

RUN apt-get update && apt-get install -y software-properties-common wget && \
    add-apt-repository universe && \
    rm -rf /var/lib/apt/lists/*

# ==========================================
# 2.3 CUDA Toolkit & TensorRT (Orin/RTX targets)
# ==========================================
RUN wget https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb && \
    dpkg -i cuda-keyring_1.1-1_all.deb && \
    rm cuda-keyring_1.1-1_all.deb && \
    apt-get update && apt-get install -y --no-install-recommends \
    cuda-toolkit-12-6 \
    libnvinfer-dev \
    libnvonnxparsers-dev \
    libnvinfer-plugin-dev \
    && rm -rf /var/lib/apt/lists/*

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
    python3.12-venv \
    wget \
    nano \
    git \
    libgtk2.0-dev \
    pkg-config \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    gcc-arm-none-eabi \
    binutils-arm-none-eabi \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-plugins-ugly \
    gstreamer1.0-libav \
    gstreamer1.0-tools \
    && rm -rf /var/lib/apt/lists/*

# ==========================================
# 4. Install Python Libraries (YOLO)
# ==========================================
RUN pip3 install --break-system-packages \
    --retries 5 \
    --timeout 120 \
    "numpy<2" \
    opencv-python \
    ultralytics \
    scipy \
    transforms3d \
    kconfiglib \
    jsonschema \
    pyros-genmsg \
    pymavlink

RUN pip3 install --break-system-packages \
    torch torchvision --index-url https://download.pytorch.org/whl/cu121  
# ==========================================
# 5. PX4 Autopilot
# ==========================================
RUN git config --global http.postBuffer 524288000 && \
    git config --global http.lowSpeedTime 300 && \
    git clone \
        --depth 1 \
        --recurse-submodules \
        --shallow-submodules \
        -j8 \
        https://github.com/PX4/PX4-Autopilot.git \
        /opt/PX4-Autopilot

RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && \
    cd /opt/PX4-Autopilot && \
    timeout 300 make px4_sitl gz_x500 || true"

# ==========================================
# 5.1 px4_msgs
# ==========================================
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && \
    mkdir -p /opt/ros2_ws/src && \
    git clone --depth 1 https://github.com/PX4/px4_msgs.git /opt/ros2_ws/src/px4_msgs && \
    cd /opt/ros2_ws && \
    colcon build --packages-select px4_msgs"
    

# ==========================================
# 6. Workspace Setup
# ==========================================
WORKDIR /home/inigo/ros2_ws
RUN mkdir -p /home/inigo/ros2_ws/src

# ==========================================
# 7. Auto-source ROS
# ==========================================
RUN echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && \
    echo "source /opt/ros2_ws/install/setup.bash" >> ~/.bashrc && \
    echo "source /home/inigo/ros2_ws/install/setup.bash" >> ~/.bashrc && \
    echo "export PATH=/usr/local/cuda/bin:\$PATH" >> ~/.bashrc && \
    echo "export LD_LIBRARY_PATH=/usr/local/cuda/lib64:\$LD_LIBRARY_PATH" >> ~/.bashrc && \
    echo "export GZ_SIM_RESOURCE_PATH=/home/inigo/ros2_ws/sar_simulation/models:\$GZ_SIM_RESOURCE_PATH" >> ~/.bashrc


#Colored PS1 prompt
RUN echo "export PS1='[\[\033[01;32m\]SAR-SWARM-2026\[\033[00m\]]:\[\033[01;34m\]\w\[\033[00m\]\$ '" >> ~/.bashrc

ENTRYPOINT ["/bin/bash"]
