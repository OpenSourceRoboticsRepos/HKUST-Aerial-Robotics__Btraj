# Btraj (ICRA 2018, Gao et al., "Online Safe Trajectory Generation for Quadrotors
# Using Fast Marching Method and Bernstein Basis Polynomial") - headless replication.
#
# Ubuntu 16.04 + ROS Kinetic (the authors' environment), CPU only.
#  * quadrotor_msgs + waypoint_generator from HKUST-Aerial-Robotics/plan_utils
#    (pinned commit) are built in an underlay workspace (/plan_ws).
#  * MOSEK is NOT used (no license). docker/mosek_shim/mosek_osqp_shim.cpp
#    implements the 19 MOSEK 8.1 C-API calls used by src/trajectory_generator.cpp
#    on top of OSQP v0.6.3 and is installed as /usr/local/lib/libmosek64.so;
#    the bundled real MOSEK binaries are deleted from the image copy, so the
#    unchanged upstream code links against the shim.
#  * The upstream package is built unchanged in /ws (sdf_tools message headers are
#    generated first and CPATH=/ws/devel/include is set for the main build - in a
#    fresh workspace b_traj_node otherwise fails with "sdf_tools/SDF.h: No such
#    file or directory", its include dirs do not contain devel/include).
#
# Demo (docker/run_demo.sh): docker/launch/headless_sim.launch = the upstream
# simulation.launch without rviz/odom_visualization, plus docker/demo_runner.py,
# which sends a sequence of 3D goals on /goal (instead of RViz clicks), lets the
# closed-loop sim fly them in a random forest (50x50x5 m, 520 random pillars,
# sensing radius 15 m, replanning on predicted collision) and evaluates every
# trajectory (duration, length, vel/acc limits, corridor containment, collisions
# with the ground-truth map). Ends with "[demo] RESULT: PASS|FAIL".
#
# Build:
#   docker build --progress=plain -t osrr/hkust-aerial-robotics__btraj:demo .
# Run (a few minutes):
#   docker run --rm --name osrr_btraj --network none -e ROS_MASTER_PORT=11460 \
#       osrr/hkust-aerial-robotics__btraj:demo
# Options (env): GOALS="x,y,z;x,y,z;..." (default 5 goals), GOAL_TIMEOUT=120 (s),
#   IS_USE_FM=false (A* front-end instead of FM*), OUT=/out (mount to keep
#   demo.log + runner.json), SHIM_EPS=1e-5 (initial OSQP eps_abs/eps_rel).
FROM ros:kinetic-ros-base-xenial

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# The ROS apt key shipped in the image has expired; refresh it.
RUN rm -f /etc/apt/sources.list.d/ros*.list \
 && (apt-key del 421C365BD9FF1F717815A3895523BAEEB01FA116 >/dev/null 2>&1 || true) \
 && (apt-get update || true) \
 && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - \
 && echo "deb http://packages.ros.org/ros/ubuntu xenial main" > /etc/apt/sources.list.d/ros1.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential cmake git libeigen3-dev libarmadillo-dev \
      ros-kinetic-tf ros-kinetic-nav-msgs ros-kinetic-visualization-msgs \
      ros-kinetic-pcl-ros ros-kinetic-pcl-conversions ros-kinetic-cv-bridge \
      ros-kinetic-image-transport ros-kinetic-cmake-modules \
      python-numpy python-scipy \
 && rm -rf /var/lib/apt/lists/*

# OSQP (open-source QP solver) used by the MOSEK-API shim.
RUN git clone --recursive --depth 1 -b v0.6.3 https://github.com/osqp/osqp.git /tmp/osqp \
 && cmake -S /tmp/osqp -B /tmp/osqp/build -DCMAKE_BUILD_TYPE=Release 2>/dev/null \
    || (mkdir -p /tmp/osqp/build && cd /tmp/osqp/build && cmake .. -DCMAKE_BUILD_TYPE=Release) \
 && cd /tmp/osqp/build && make -j8 && make install && ldconfig && rm -rf /tmp/osqp

# plan_utils messages + waypoint generator (underlay workspace)
RUN mkdir -p /plan_ws/src && cd /tmp \
 && git clone https://github.com/HKUST-Aerial-Robotics/plan_utils.git \
 && cd plan_utils && git checkout a38f2a238a8ea2164512768e841d91b7c5e58554 \
 && cp -r quadrotor_msgs waypoint_generator /plan_ws/src/ && rm -rf /tmp/plan_utils \
 && source /opt/ros/kinetic/setup.bash && cd /plan_ws && catkin_make -j8 2>&1 | tail -n 5

# Upstream package (unchanged) + MOSEK-API shim
COPY . /ws/src/Btraj
RUN rm -rf /ws/src/Btraj/third_party/mosek/lib \
 && g++ -O2 -shared -fPIC -std=c++11 -Wl,-soname,libmosek64.so \
      -I/ws/src/Btraj/third_party/mosek/include -I/usr/local/include/osqp \
      /ws/src/Btraj/docker/mosek_shim/mosek_osqp_shim.cpp -o /usr/local/lib/libmosek64.so \
      -L/usr/local/lib -losqp \
 && ldconfig \
 && source /plan_ws/devel/setup.bash && cd /ws \
 && (catkin_make -j8 sdf_tools_generate_messages_cpp > /tmp/cm0.log 2>&1 || (grep -B2 -A8 -iE ' error|fatal' /tmp/cm0.log | head -80; false)) \
 && ls /ws/devel/include/sdf_tools \
 && (CPATH=/ws/devel/include catkin_make -j8 > /tmp/cm.log 2>&1 || (grep -B2 -A8 -iE ' error|fatal' /tmp/cm.log | head -120; false)) \
 && tail -n 5 /tmp/cm.log \
 && test -x /ws/devel/lib/bezier_planer/b_traj_node \
 && ldd /ws/devel/lib/bezier_planer/b_traj_node | grep -E 'mosek|osqp'

RUN chmod +x /ws/src/Btraj/docker/*.sh /ws/src/Btraj/docker/*.py
WORKDIR /ws
CMD ["/ws/src/Btraj/docker/run_demo.sh"]
