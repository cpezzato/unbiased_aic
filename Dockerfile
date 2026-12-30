# Unbiased Active Inference for Classical Control (Baioumy, Pezzato, Ferrari, Hawes; IROS 2022)
# Replication image: ROS 1 Noetic catkin build of the AIC / u-AIC torque controller node
# + GNU Octave for the paper's 2-DOF MATLAB simulation study (matlab/).
#
# Build:   docker build --progress=plain -t osrr/cpezzato__unbiased_aic:demo .
#
# Run the full headless demo (Octave 2-DOF study with 20 of the 100 random reaching
# tasks, then the C++ ROS node in closed loop with a fake Panda, AIC and u-AIC):
#          docker run --rm --name osrr_uaic osrr/cpezzato__unbiased_aic:demo
#   all 100 tasks (as in the paper's statistical analysis, ~a few minutes per controller):
#          docker run --rm --name osrr_uaic -e N_SAMPLES=100 osrr/cpezzato__unbiased_aic:demo
#   only one part:            -e RUN_ROS=0   or   -e RUN_OCTAVE=0
#   keep traces (CSV) / results:  -v $PWD/out:/tmp/out
#
# On a real Panda (franka_ros torque interface), the upstream usage is
#          roslaunch unbiased_aic unbiased_aic.launch   (or aic.launch)
#          rosrun unbiased_aic test_controller.py
# No GPU needed.

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential libeigen3-dev python3-catkin-tools python3-numpy \
        ros-noetic-sensor-msgs ros-noetic-geometry-msgs ros-noetic-std-msgs \
        ros-noetic-message-generation ros-noetic-message-runtime ros-noetic-roslaunch \
        octave \
    && rm -rf /var/lib/apt/lists/*

COPY . /ws/src/unbiased_aic
WORKDIR /ws
# The library target in CMakeLists.txt lacks add_dependencies() on the generated
# message headers (unbiased_aic/reference.h) -> race in a parallel build. Generate
# the messages first, then build everything.
RUN . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release unbiased_aic_generate_messages_cpp \
    && catkin_make -DCMAKE_BUILD_TYPE=Release \
    && test -x devel/lib/unbiased_aic/unbiased_aic_uAIC

CMD ["/ws/src/unbiased_aic/docker/run_demo.sh"]
