FROM ros:humble-ros-base

ENV EIGEN_VERSION="3.3.3"
ENV COLCON_WS=/root/colcon_ws

# Install dependencies
RUN apt-get update && apt-get install -y \
    git \
    cmake \
    libgoogle-glog-dev \
    python3-colcon-common-extensions && \
    rm -rf /var/lib/apt/lists/* && \
    # install eigen
    git clone https://gitlab.com/libeigen/eigen.git && \
    cd eigen && \
    git checkout tags/${EIGEN_VERSION} && \
    mkdir build && cd build && \
    cmake .. && make install && \
    cd ../.. && rm -rf eigen && \
    # create gnss_comm directory
    mkdir -p $COLCON_WS/src/gnss_comm/

# Copy the local replica of gnss_comm
COPY ./ $COLCON_WS/src/gnss_comm/
# use the following line if you only have this dockerfile
# RUN cd $COLCON_WS/src && git clone https://github.com/HKUST-Aerial-Robotics/gnss_comm.git

# Build gnss_comm
WORKDIR $COLCON_WS
ENV TERM xterm
ENV PYTHONIOENCODING UTF-8
RUN colcon build --packages-select gnss_comm --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    sed -i '/exec "$@"/i \
            source "/root/colcon_ws/install/setup.bash"' /ros_entrypoint.sh

# Set up environment
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && \
    echo "source $COLCON_WS/install/setup.bash" >> ~/.bashrc
