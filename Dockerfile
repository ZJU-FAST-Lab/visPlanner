# visPlanner (IROS 2021) -- visibility-aware trajectory optimization for aerial tracking.
# ROS 1 Noetic image that builds the catkin workspace (CPU point-cloud renderer, no CUDA)
# and runs a headless tracking demo.
#
# Build:   docker build -t visplanner .
#
# Headless demo (target drone gets a goal, tracker drone follows it; prints
#          per-second tracking stats and "[demo] RESULT: PASS|FAIL"):
#          docker run --rm visplanner
#          docker run --rm -e DEMO_GOAL="10.0 -3.5 1.0" -e DEMO_TIMEOUT=60 visplanner
#
# Interactive (README workflow, X11 host):
#          xhost +local:docker
#          docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix visplanner \
#              bash -c "roslaunch ego_planner rviz.launch & roslaunch ego_planner tracking.launch"
#          then use "3D Nav Goal" in RViz to move the target drone.
#
# Build jobs: set with --build-arg JOBS=<n> (default 3).

FROM osrf/ros:noetic-desktop-full

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        git gfortran libarmadillo-dev libblas-dev libf2c2-dev python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# bezier_predict links OOQP (ooqpgensparse ooqpsparse ooqpgondzio ooqpbase blas ma27
# gfortran f2c), which the README does not mention. OOQP's sparse solver needs HSL MA27,
# which is only available after registering/accepting the HSL licence, so
# docker/ma27_dense.cpp provides the four ma27 routines with a dense LU factorization
# (same results for the small prediction QPs) and is installed as libma27.a.
ARG OOQP_COMMIT=460ba0e
COPY docker/ma27_dense.cpp /opt/src/ma27_dense.cpp
RUN cd /opt/src \
    && g++ -O2 -fPIC -c ma27_dense.cpp -o ma27_dense.o \
    && ar rcs /usr/local/lib/libma27.a ma27_dense.o \
    && git clone https://github.com/emgertz/OOQP.git \
    && cd OOQP && git checkout ${OOQP_COMMIT} \
    && ./configure CXXFLAGS="-O2 -fPIC" MA27LIB=/usr/local/lib/libma27.a \
    && make all_libs all_headers \
    && make install_headers install_libs \
    && cd / && rm -rf /opt/src

COPY . /visplanner
WORKDIR /visplanner

# The upstream local_sensing package hard-codes ENABLE_CUDA=true with sm_75; switch
# to the CPU point-cloud renderer (README: "change the CUDA option ... based on your GPU").
# Message packages are generated first: their dependents do not declare the dependency,
# so a parallel catkin_make races on the generated headers.
RUN sed -i 's/^set(ENABLE_CUDA true)/set(ENABLE_CUDA false)/' \
        src/uav_simulator/local_sensing/CMakeLists.txt \
    && . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j${JOBS} \
           quadrotor_msgs_generate_messages multi_map_server_generate_messages \
           traj_utils_generate_messages \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j${JOBS} \
    && rm -rf build

RUN chmod +x docker/entrypoint.sh docker/run_demo.sh \
    && useradd -m -s /bin/bash demo \
    && chown -R demo:demo /visplanner

USER demo
ENTRYPOINT ["/visplanner/docker/entrypoint.sh"]
CMD ["/visplanner/docker/run_demo.sh"]
