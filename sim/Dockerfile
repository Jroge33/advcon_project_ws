FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
    libgl1-mesa-dri \
    novnc \
    openbox \
    ros-jazzy-ros-gz \
    ros-jazzy-turtlebot4-simulator \
    websockify \
    x11vnc \
    xauth \
    xvfb \
    && rm -rf /var/lib/apt/lists/*

COPY launch-desktop.sh /usr/local/bin/launch-desktop
RUN chmod +x /usr/local/bin/launch-desktop

ENV LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
WORKDIR /workspace
CMD ["xvfb-run", "-a", "-s", "-screen 0 1280x800x24 +extension GLX", "/usr/local/bin/launch-desktop"]
