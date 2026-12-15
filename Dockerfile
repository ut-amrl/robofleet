# Robofleet (IROS 2021) replication image: robofleet_server (Node.js) and the
# ROS 1 robofleet_client (C++/Qt WebSockets), with a headless demo where two
# robot clients exchange ROS messages through the server.
#
# The component repositories are git submodules of this meta-repository; the
# image clones them at the commits pinned by the superproject, so a plain
# (non-recursive) clone is enough to build:
#   docker build -t osrr/ut-amrl__robofleet:demo .
#   docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/ut-amrl__robofleet:demo
# The demo prints "[demo] RESULT: PASS|FAIL" for the robot-to-robot exchange
# and "[demo] OVERALL: PASS|FAIL" including the upstream unit tests.
# CPU only. Build jobs are limited with MAKE_JOBS (default 3).
FROM ros:melodic-robot

ARG MAKE_JOBS=3
ARG CLIENT_COMMIT=97ed087e9d86c94acd0370614fd16fa49f65821d
ARG SERVER_COMMIT=763f9d80a810247148a7fbc4756a96de00c3bc49
ARG NODE_VERSION=14.21.3

# The ROS apt key shipped in the Melodic image has expired; refresh it.
RUN rm -f /etc/apt/sources.list.d/ros*.list \
 && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg xz-utils \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" > /etc/apt/sources.list.d/ros1.list \
 && apt-get update && apt-get install -y --no-install-recommends \
      git build-essential cmake qt5-default libqt5websockets5-dev \
      ros-melodic-nav-msgs ros-melodic-sensor-msgs ros-melodic-geometry-msgs \
 && rm -rf /var/lib/apt/lists/*

# Node.js 14 (robofleet_server targets Node 10+, TypeScript 3.9, jest 26)
RUN curl -fsSL https://nodejs.org/dist/v${NODE_VERSION}/node-v${NODE_VERSION}-linux-x64.tar.xz \
      | tar -xJ -C /usr/local --strip-components=1 \
 && npm install -g yarn@1.22.19

# robofleet_server at the pinned commit
RUN git clone https://github.com/ut-amrl/robofleet_server /opt/robofleet/server \
 && git -C /opt/robofleet/server checkout ${SERVER_COMMIT}
COPY docker/config_server.ts /opt/robofleet/server/src/config.ts
RUN cd /opt/robofleet/server && yarn install --frozen-lockfile && yarn build

# robofleet_client at the pinned commit; its robofleet_client_lib submodule
# uses an SSH URL, so rewrite it to HTTPS.
RUN git clone https://github.com/ut-amrl/robofleet_client /opt/robofleet/client_a \
 && cd /opt/robofleet/client_a && git checkout ${CLIENT_COMMIT} \
 && git -c url."https://github.com/".insteadOf="git@github.com:" submodule update --init --recursive \
 && cp src/config.example.hpp src/config.hpp
# robotB: same client, receiver configuration
RUN cp -r /opt/robofleet/client_a /opt/robofleet/client_b
COPY docker/config_receiver.hpp /opt/robofleet/client_b/src/config.hpp
RUN . /opt/ros/melodic/setup.sh \
 && for c in client_a client_b; do \
      mkdir -p /opt/robofleet/$c/build && cd /opt/robofleet/$c/build \
      && cmake .. && MAKEFLAGS=-j${MAKE_JOBS} make -j${MAKE_JOBS} || exit 1; \
    done

COPY docker /opt/robofleet/docker

RUN useradd -m -s /bin/bash robofleet && chown -R robofleet /opt/robofleet
USER robofleet
WORKDIR /opt/robofleet
CMD ["/opt/robofleet/docker/run_demo.sh"]
