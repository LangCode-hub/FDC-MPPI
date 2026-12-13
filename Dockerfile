# FDC-MPPI (IROS 2026): Gazebo simulation of a Unitree GO2 navigating with
# Fast Disturbance-Compensated MPPI (ROS Noetic + Gazebo 11, CPU only).
#
# Build:
#   docker build -t osrr/langcode-hub__fdc-mppi:demo .
#
# Run the headless demo (Gazebo server + costmap/EDT + FR-MHE + MPPI controller;
# the robot stands up, trots to the goal (5.1, 2.0) through the obstacle field of
# earth.world and the script prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=45 osrr/langcode-hub__fdc-mppi:demo
#
# Options (environment variables):
#   DEMO_TIMEOUT=600       wall-clock seconds allowed for the navigation phase
#   DEMO_PHYSICS_STEP=0.001 physics step of the earth.world copy used (upstream 0.0002;
#                          empty = run the unmodified upstream world)
#   DEMO_DISTURBANCE=1     also press '3' once trotting starts (30 N push for 2.5 s)
#   DEMO_OUTPUT_DIR=/out   where trajectory.csv and the node logs are written
#                          (default: a fresh temporary directory)
#
# Interactive use (as in the upstream README; four shells in one container):
#   docker run --rm -it --cpus=3 osrr/langcode-hub__fdc-mppi:demo bash
#   roslaunch /opt/fdc_demo/fdc_mppi_headless.launch      # or gazeboSim.launch with a display
#   rosrun go2_costmap_demo laser_to_costmap
#   python3 src/fr_mhe_estimation/src/fr_mhe_node.py
#   ./devel/lib/unitree_guide/junior_ctrl                  # keys: 2 = stand, 4 = MPPI trot

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libeigen3-dev liblcm-dev libopencv-dev zlib1g-dev \
        python3-numpy \
        ros-noetic-cv-bridge ros-noetic-gazebo-ros ros-noetic-gazebo-ros-control \
        ros-noetic-laser-geometry ros-noetic-costmap-2d ros-noetic-robot-state-publisher \
        ros-noetic-ros-control ros-noetic-ros-controllers ros-noetic-tf2-geometry-msgs \
    && rm -rf /var/lib/apt/lists/*

# libxlsxwriter (used by robot_state_collector) is not packaged for Ubuntu 20.04:
# build the release from source.
ARG XLSXWRITER_VERSION=1.1.5
ADD https://github.com/jmcnamara/libxlsxwriter/archive/refs/tags/RELEASE_${XLSXWRITER_VERSION}.tar.gz /tmp/libxlsxwriter.tar.gz
RUN mkdir /tmp/libxlsxwriter && tar -xzf /tmp/libxlsxwriter.tar.gz -C /tmp/libxlsxwriter --strip-components=1 \
    && make -C /tmp/libxlsxwriter -j3 && make -C /tmp/libxlsxwriter install INSTALL_DIR=/usr/local \
    && ldconfig && rm -rf /tmp/libxlsxwriter /tmp/libxlsxwriter.tar.gz

RUN useradd -m -s /bin/bash fdc
COPY --chown=fdc:fdc FDC-MPPI /home/fdc/FDC-MPPI
USER fdc
WORKDIR /home/fdc/FDC-MPPI

# Replication patch (see docker/patches/timeMarker.h): the controller clock follows
# Gazebo's simulated time, so it stays stable when Gazebo runs below real time
# (with --cpus=3 the MPPI sampler leaves Gazebo at a real-time factor of ~0.15).
# Build with --build-arg SIM_CLOCK_PATCH=0 to compile the upstream wall-clock version.
ARG SIM_CLOCK_PATCH=1
COPY --chown=fdc:fdc docker/patches /home/fdc/replication_patches
RUN if [ "$SIM_CLOCK_PATCH" = "1" ]; then \
        cp /home/fdc/replication_patches/timeMarker.h \
           src/unitree_guide/unitree_guide/include/common/timeMarker.h; \
    fi

# src/CMakeLists.txt is tracked as a plain text file holding the path of
# catkin's toplevel.cmake; turn it back into the symlink catkin_make expects.
RUN rm -f src/CMakeLists.txt \
    && ln -s /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt \
    && . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

COPY docker /opt/fdc_demo

RUN echo 'source /opt/ros/noetic/setup.bash' >> /home/fdc/.bashrc \
    && echo 'source /home/fdc/FDC-MPPI/devel/setup.bash' >> /home/fdc/.bashrc

CMD ["bash", "/opt/fdc_demo/run_demo.sh"]
