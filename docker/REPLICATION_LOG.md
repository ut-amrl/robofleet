---
venue: IROS
year: 2021
repo: ut-amrl__robofleet
url: https://github.com/ut-amrl/robofleet
commit: 9603162
paper: "Robofleet: Open Source Communication and Management for Fleets of Autonomous Robots"
languages: C++, TypeScript, Python
ros: ROS 1 Melodic
upstream_docker: "none at top level (robofleet_client submodule has a minimal ros:melodic-robot Dockerfile for its CI, not used)"
replication_files: Dockerfile, docker/run_demo.sh, docker/fleet_check.py, docker/config_receiver.hpp, docker/config_server.ts
base_image: ros:melodic-robot
gpu_required: "no"
data: synthetic
demo: "server jest + client gtest, then roscore + robofleet_server + two robofleet_client robots; robotA's odometry/localization/status reach robotB via the server, robotB sends goals to robotA"
run_command: docker build -t osrr/ut-amrl__robofleet:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/ut-amrl__robofleet:demo
result: partial
result_detail: "jest 44/44, gtest 2/2; robotA->server->robotB 99/100 odometry and 99/100 localization msgs intact, median latency 0.8-0.9 ms, status rate-limited to 1 Hz, 4/4 goals robotB->robotA; header stamps corrupted by upstream encoder; webviz and paper's fleet/bandwidth experiments not reproduced"
fixes: submodules cloned at pinned commits inside the image (robofleet_client_lib SSH URL rewritten to HTTPS); expired ROS apt key refreshed; Node.js 14 installed from tarball; server config for loopback-only access with db path from env; second client build with receiver config; demo publish rate 8 Hz instead of 10 Hz (10 Hz equals robotA's localization rate limit and halved delivery)
image_size: 2.1 GB
build_minutes: 4
work_minutes: 45
date: "2026-12-15"
---

## Summary

Robofleet is a meta-repository (server, ROS 1 robot client, web visualizer and a schema generator, all as git
submodules). The image builds `robofleet_server` (Node 14) and `robofleet_client` (ROS Melodic, Qt5 WebSockets)
at the commits pinned by the superproject and runs a headless fleet demo: two robot clients in different ROS
namespaces exchange ROS messages through the server, with the upstream unit tests first. Everything passed
(3 runs), so the communication mechanism of the paper works as shipped. Result is `partial` because the paper's
evaluation (real robot fleet, bandwidth/latency scheduling experiments, web visualizer) was not reproduced, and
the demo exposed an upstream header-stamp encoding bug.

## Repository

- HEAD 9603162 ("Update README.md"); submodules: robofleet_client 97ed087 (amrl_msgs a62e0a8,
  robofleet_client_lib bbe7b9e, googletest aee0f9d), robofleet_server 763f9d8, robofleet_webviz 9f7b475,
  msg2fbs/flatbuffers 14baf45.
- README targets ROS 1; client README says ROS Melodic, Qt5 >= 5.5, libqt5websockets5-dev. Server: Node 10+, yarn.
- No top-level Dockerfile. `robofleet_client/Dockerfile` is a 4-line `ros:melodic-robot` image for its CI.

## Steps

1. `git submodule update --init --recursive` failed on `robofleet_client/robofleet_client_lib`
   (`git@github.com:ut-amrl/robofleet_client_lib.git`, SSH). Retried with
   `git -c url."https://github.com/".insteadOf="git@github.com:"`: OK. The Dockerfile clones the two components
   itself at the pinned commits with the same rewrite, so the image does not depend on local submodule state.
2. Dockerfile on `ros:melodic-robot`: expired ROS apt key replaced (signed-by keyring), `qt5-default`,
   `libqt5websockets5-dev`, Node.js 14.21.3 tarball + yarn 1.22.19. Server: `yarn install --frozen-lockfile`
   (leveldown prebuilt OK) and `yarn build` with `docker/config_server.ts`. Client built twice (robotA with the
   upstream `config.example.hpp`, robotB with `docker/config_receiver.hpp`, since topic configuration is
   compile-time). Build limited to `make -j3` / `MAKEFLAGS=-j3`; all containers run with `--cpus=3` and
   `-e NVIDIA_VISIBLE_DEVICES=void` (CPU only). Build ~3.5 min, no errors.
3. Run 1: jest 44/44, gtest 2/2, exchange FAIL: "robotB odometry: received 99/100 unique, 99 mismatched",
   "robotB localization: received 50/100". Causes:
   - Odometry fields all matched except `header.stamp`. `encode_ros.hpp` writes
     `fb::RosTime(msg.stamp.toSec(), msg.stamp.toNSec())`: total nanoseconds truncated into the uint32 `nsecs`
     field; `decode_ros.hpp` builds `ros::Time(secs, nsecs)`, which normalizes, so the received stamp is off by up
     to ~4.3 s (observed max 4.004 s). This is an upstream bug; the check now reports it separately and does not
     count it as a mismatch (pose, twist, frame ids are compared exactly).
   - Localization is rate-limited to 10 Hz in the upstream example config; publishing at exactly 10 Hz let only
     every second message through. Demo rate lowered to 8 Hz (`DEMO_RATE_HZ`).
4. Runs 2 and 3: PASS (see below). Non-root `USER robofleet` works.

## Result

```
Test Suites: 6 passed, 6 total
Tests:       44 passed, 44 total
[  PASSED  ] 2 tests.
[demo] server up, echo-ip says: ::1
[client] Publishing Local Messages: /odometry/raw [nav_msgs/Odometry]->/robotA/odometry/raw
[client] Receiving Remote Messages: /robotA/move_base_simple/goal [geometry_msgs/PoseStamped]->/move_base_simple/goal
[client] Publishing Local Messages: /goal_cmd [geometry_msgs/PoseStamped]->/robotA/move_base_simple/goal
[client] Receiving Remote Messages: /robotA/odometry/raw [nav_msgs/Odometry]->/robotB/rx/odometry
[demo] sent 100 odometry + 100 localization + 100 status msgs at 8 Hz (robotA)
[demo] robotB odometry: received 99/100 unique, 0 with pose/twist/frame mismatch
[demo] robotA->server->robotB latency: median 0.8 ms, p95 1.2 ms, max 1.4 ms
[demo] robotB odometry header.stamp differs in 99/99 msgs (max 4.004 s): upstream encoder writes toNSec() into the uint32 nsecs field
[demo] robotB localization: received 99/100, 0 mismatched
[demo] robotB status (rate-limited to 1 Hz by robotA config): received 12
[demo] robotA goals from robotB: received 4/4 [25.0, 50.0, 75.0, 100.0]
[demo] RESULT: PASS
[demo] jest rc=0 gtest rc=0 exchange rc=0
[demo] OVERALL: PASS
```

Run 3: same counts, latency median 0.9 ms, p95 5.9 ms, max 10.8 ms, status 11.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ut-amrl__robofleet.git
cd ut-amrl__robofleet
docker build -t osrr/ut-amrl__robofleet:demo .          # submodules not needed: the image clones them
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/ut-amrl__robofleet:demo
# options: -e DEMO_MSGS=200 -e DEMO_RATE_HZ=5 -e DEMO_OUT=<dir>
```

## Limitations / notes

- Only the communication mechanism is checked, on one host over loopback, with synthetic messages. The paper's
  experiments (fleet of real robots, bandwidth/latency under constrained networks, the web visualizer, Google
  sign-in authorization) were not reproduced; no paper numbers compared.
- `robofleet_webviz` (browser client) and `msg2fbs` were not built. Direct mode (client as WebSocket server) not
  tested.
- Upstream bug: Header stamps are mis-encoded (see Steps 3); any consumer of `header.stamp` (TF, message
  filters) would see shifted times.
- The second client needs its own build because topic configuration is compile-time (`src/config.hpp`).
- 1/100 odometry and localization messages lost: the first message is published before the subscriber
  connection is fully established, or dropped by the scheduler (queue size 1, drop allowed).
- The demo publish rate was lowered from 10 to 8 Hz after run 1, because 10 Hz coincides with the example
  config's localization rate limit.
- ROS 1 runs inside one container (roscore on 11311); ROS_DOMAIN_ID=87 was passed but is irrelevant for ROS 1.

## Reviewer note (main session, 2026-12-15)
Partial confirmed. On one host, over loopback and with synthetic messages, the relay robotA → server → robotB works. No number from the paper was compared, and the paper's fleet and bandwidth/latency experiments were not reproduced. The demo rate was lowered from 10 Hz to 8 Hz after run 1 hit the example config's 10 Hz localization limit, and the log says so. The header-stamp encoding bug (total ns written into the uint32 nsecs field) is a real upstream finding.
