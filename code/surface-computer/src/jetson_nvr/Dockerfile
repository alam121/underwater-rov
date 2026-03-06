# Base image: ROS 2 Humble on Jetson Nano
FROM dustynv/ros:humble-ros-base-l4t-r32.7.1

# 1. NUKE THE BROKEN REPO & INSTALL TOOLS
RUN rm -f /etc/apt/sources.list.d/ros*.list && \
    apt-get update && apt-get install -y \
    openssh-server \
    gstreamer1.0-tools gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly \
    libgstreamer1.0-dev \
    python3-gst-1.0 python3-gi gir1.2-gstreamer-1.0 \
    nano git iputils-ping net-tools \
    && rm -rf /var/lib/apt/lists/*

# 2. CONFIGURE SSH SERVER (Port 2222) AND USERS
RUN mkdir /var/run/sshd && \

    # Set root password and allow root SSH login (needed for VS Code remote as root)
    echo 'root:risc' | chpasswd && \
    sed -i 's/#PermitRootLogin prohibit-password/PermitRootLogin yes/' /etc/ssh/sshd_config && \

    # Setup 'tayeb' user (default user)
    useradd -m -s /bin/bash tayeb && \
    echo 'tayeb:1' | chpasswd && \
    usermod -aG sudo tayeb && \
    echo 'tayeb ALL=(ALL) NOPASSWD:ALL' >> /etc/sudoers && \

    # Configure SSH port
    sed -i 's/#Port 22/Port 2222/' /etc/ssh/sshd_config && \

    # Ensure terminal environment is set up for users
    echo 'export PATH=$PATH:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin' >> /etc/bash.bashrc

# 3. VS CODE COMPATIBILITY FIX (removed)
# Removed VS Code server compatibility script to keep image minimal.
# If you need VS Code remote support later, re-add a small helper script or
# use Remote-SSH to connect to the container's SSH server instead.

# 4. SETUP WORKSPACE
WORKDIR /root/workspace
ENV GST_DEBUG=2

# 5. START
# Start the SSH server in foreground (minimal image, no VS Code helpers)
CMD ["/usr/sbin/sshd", "-D"]