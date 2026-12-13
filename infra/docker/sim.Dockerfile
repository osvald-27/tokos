FROM osrf/ros:jazzy-desktop

RUN apt-get update && apt-get install -y \
    ros-jazzy-ros-gz \
    python3-pytest \
    python3-yaml \
    python3-serial \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

ENV TOKOS_ROOT=/tokos
WORKDIR /tokos
CMD ["bash"]
