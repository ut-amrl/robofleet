#pragma once
// Robofleet client configuration for the replication demo's second robot
// ("robotB"). It receives robotA's odometry, localization and status from
// robofleet_server and sends a navigation goal back to robotA.
#include <amrl_msgs/Localization2DMsg.h>
#include <amrl_msgs/RobofleetStatus.h>
#include <amrl_msgs/RobofleetSubscription.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>

#include <string>

#include "RosClientNode.hpp"
#include "WebVizConstants.hpp"
#include "topic_config.hpp"

using namespace topic_config;

namespace config {
static const std::string ros_node_name = "robofleet_client";
static const std::string host_url = "ws://localhost:8080";
static const bool wait_for_pongs = true;
static const uint64_t max_queue_before_waiting = 5;
static const bool direct_mode = false;
static const quint16 direct_mode_port = 8080;
static const quint64 direct_mode_bytes_per_sec = 2048000;
static const int verbosity = 1;

static void configure_msg_types(RosClientNode& cn) {
  cn.configure(SendLocalTopic<amrl_msgs::RobofleetSubscription>()
                   .from("/subscriptions")
                   .to(webviz_constants::subscriptions_topic)
                   .no_drop(true));

  // command robotA: local /goal_cmd -> remote /robotA/move_base_simple/goal
  cn.configure(SendLocalTopic<geometry_msgs::PoseStamped>()
                   .from("/goal_cmd")
                   .to("/robotA/move_base_simple/goal")
                   .no_drop(true));

  // receive robotA's data into this robot's namespace (rx/...)
  cn.configure(ReceiveRemoteTopic<nav_msgs::Odometry>()
                   .from("/robotA/odometry/raw")
                   .to("rx/odometry"));
  cn.configure(ReceiveRemoteTopic<amrl_msgs::Localization2DMsg>()
                   .from("/robotA/localization")
                   .to("rx/localization"));
  cn.configure(ReceiveRemoteTopic<amrl_msgs::RobofleetStatus>()
                   .from("/robotA/status")
                   .to("rx/status"));
}
}  // namespace config
