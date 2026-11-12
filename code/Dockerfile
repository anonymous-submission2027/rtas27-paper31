FROM ros:humble

SHELL ["/bin/bash", "-c"]

# dependencies
ARG DEBIAN_FRONTEND=noninteractive
RUN rm -f /etc/apt/apt.conf.d/docker-clean; echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache
RUN --mount=target=/var/lib/apt/lists,type=cache,sharing=private \
    --mount=target=/var/cache/apt,type=cache,sharing=private \
    apt-get update --fix-missing && \
    apt-get install -y git \
                       nano \
                       vim \
                       tmux \
                       python3-pip \
                       clang-15 \
                       clangd-15 \
                       ninja-build \
                       ccache \
                       valgrind

RUN apt-get -y dist-upgrade

RUN mkdir -p /ros_ws

# copy package manifests first for rosdep/colcon caching
COPY ./src/preempt_executor/package.xml /ros_ws/src/preempt_executor/
COPY ./src/simple_timer/package.xml /ros_ws/src/simple_timer/
COPY ./src/casestudy_tools/package.xml /ros_ws/src/casestudy_tools/
COPY ./src/casestudy/package.xml /ros_ws/src/casestudy/

# ros package dependencies
RUN --mount=target=/var/lib/apt/lists,type=cache,sharing=private \
    --mount=target=/var/cache/apt,type=cache,sharing=private \
    source /opt/ros/humble/setup.bash && \
        cd /ros_ws && \
        rosdep install -i --from-path src --rosdistro humble -y

# colcon mixins used by colcon_defaults.yaml (ninja, compile-commands, clang)
RUN colcon mixin update default

# clang setup
RUN update-alternatives --install /usr/bin/clang clang /usr/bin/clang-15 15
RUN update-alternatives --install /usr/bin/clang++ clang++ /usr/bin/clang++-15 15

# copy the rest
COPY . /ros_ws

# build
RUN source /opt/ros/humble/setup.bash && \
    cd /ros_ws && \
    colcon build

WORKDIR /ros_ws

RUN echo "export RCUTILS_COLORIZED_OUTPUT=1" >> ~/.bashrc
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
RUN echo "source /ros_ws/install/setup.bash" >> ~/.bashrc

RUN git config --global --add safe.directory '*'

CMD ["bash"]
