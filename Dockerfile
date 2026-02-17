FROM iiwa_toolkit_ns:latest AS base

USER root


# User provided arguments
ARG HOST_GID=1000
ARG GIT_NAME=""
ARG GIT_EMAIL=""
ARG USE_SIMD=OFF
### Add the user to the current GID of the host to avoid permisson issues in volumes
ENV USER_GROUP=${USER}
RUN if [ "HOST_GID" != "1000"] ; \
    then groupadd --gid ${HOST_GID} host_group && \
    usermod ${USER} -g ${HOST_GID} && \ 
    usermod ${USER} -a -G ${USER_GROUP}; fi

# Install catkin tools
RUN apt update --fix-missing && apt upgrade -y && apt clean
RUN apt install -y \
    ros-noetic-tf-conversions \
    ros-noetic-rqt-reconfigure \
    libeigen3-dev

# qpoases
WORKDIR /source
RUN git clone https://github.com/coin-or/qpOASES.git
RUN cd qpOASES && git checkout 67ae315f9033cc1d50f39bf22a913996c4eb52fd
RUN cd qpOASES && mkdir build && cd build && cmake ../ && make && sudo make install
RUN cd qpOASES && cd build && cmake -DBUILD_SHARED_LIBS=ON ../ && make && sudo make install

USER ${USER}
WORKDIR ${HOME}/ros_ws/src

# ------------------------------- PRIVATE REPO ------------------------------- 
# Need to be root to clone private repo

# iiwa_sim_models_poses
WORKDIR /home/${USER}/ros_ws/src
USER root
RUN --mount=type=ssh git clone -b mb_dev git@github.com:epfl-lasa/iiwa_sim_models_poses.git

# dual_arm_pregrab
WORKDIR ${HOME}/ros_ws/src
RUN --mount=type=ssh git clone -b feat/clean git@github.com:epfl-lasa/dual_arm_pregrab.git


USER ${USER}
# ------------------------------- PRIVATE REPO END ------------------------------- 

# sg_differentiation
WORKDIR ${HOME}/ros_ws/src
RUN git clone https://github.com/epfl-lasa/sg_differentiation.git

# Copy dual arm related folder inside docker
WORKDIR ${HOME}/ros_ws/src
COPY ./dual_arm_ros_interface ./dual_arm_ros_interface
COPY ./dual_arm_controller ./dual_arm_controller
COPY ./dual_arm_utilities ./dual_arm_utilities


# Copy necessary files
WORKDIR ${HOME}/ros_ws/src
COPY ./common_config.cmake ./common_config.cmake
COPY ./.clang-format ./.clang-format

# Build ros workspace
WORKDIR /home/${USER}/ros_ws
RUN source /home/${USER}/.bashrc && rosdep install --from-paths src --ignore-src -r -y
RUN source ${HOME}/.bashrc && source /opt/ros/noetic/setup.bash && catkin build

# Add the workspace to the bashrc
USER root
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc && \
    echo "source ${HOME}/ros_ws/devel/setup.bash" >> ~/.bashrc
    
# Make ${USER} a homeowner
RUN chown -R ${USER} /home/${USER}

USER ${USER}

USER ${USER}
CMD [ "bash" ]
