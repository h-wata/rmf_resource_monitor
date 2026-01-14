/*********************************************************************
 * Copyright (c) 2024, SoftBank Corp.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 ********************************************************************/

#ifndef MUTEX_GROUP_MANAGER_HPP
#define MUTEX_GROUP_MANAGER_HPP

#include <curl/curl.h>
#include <yaml-cpp/yaml.h>

#include <builtin_interfaces/msg/time.hpp>
#include <limits>
#include <mutex>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmf_fleet_msgs/msg/mutex_group_assignment.hpp>
#include <rmf_fleet_msgs/msg/mutex_group_manual_release.hpp>
#include <rmf_fleet_msgs/msg/mutex_group_request.hpp>
#include <rmf_fleet_msgs/msg/mutex_group_states.hpp>
#include <rmf_traffic_msgs/msg/participants.hpp>
#include <string>
#include <unordered_map>

class MutexGroupManager : public rclcpp::Node
{
public:
  MutexGroupManager();

private:
  // Constant for unclaimed state
  static constexpr uint64_t UNCLAIMED = std::numeric_limits<uint64_t>::max();

  // Structure to represent mutex group state
  struct MutexGroupState
  {
    std::string group_name_;
    uint64_t claimant_;  // UNCLAIMED when not occupied
    builtin_interfaces::msg::Time claim_time_;
    int64_t timeout_ms_;
    int64_t last_heartbeat_ms_;
  };

  // ROS parameters
  std::string node_id_;
  std::string building_id_;
  std::string server_url_;
  std::string mutex_config_file_;
  int64_t heartbeat_timeout_ms_;
  int64_t state_publish_rate_hz_;
  int64_t heartbeat_check_interval_sec_;
  bool block_on_failure_;

  // Internal state
  std::unordered_map<std::string, MutexGroupState> mutex_states_;
  std::mutex state_mutex_;

  // Participant ID to robot name mapping
  std::unordered_map<uint64_t, std::string> participant_names_;
  std::mutex participant_mutex_;

  // ROS2 subscriptions
  rclcpp::Subscription<rmf_fleet_msgs::msg::MutexGroupRequest>::SharedPtr request_subscription_;
  rclcpp::Subscription<rmf_fleet_msgs::msg::MutexGroupManualRelease>::SharedPtr manual_release_subscription_;
  rclcpp::Subscription<rmf_traffic_msgs::msg::Participants>::SharedPtr participants_subscription_;

  // ROS2 publishers
  rclcpp::Publisher<rmf_fleet_msgs::msg::MutexGroupStates>::SharedPtr states_publisher_;

  // Timers
  rclcpp::TimerBase::SharedPtr state_publish_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_check_timer_;

  // Callbacks
  void mutexGroupRequestCallback(rmf_fleet_msgs::msg::MutexGroupRequest::SharedPtr msg);
  void manualReleaseCallback(rmf_fleet_msgs::msg::MutexGroupManualRelease::SharedPtr msg);
  void participantsCallback(rmf_traffic_msgs::msg::Participants::SharedPtr msg);
  void statePublishTimerCallback();
  void heartbeatCheckTimerCallback();

  // Business logic
  auto processLockRequest(
    const std::string & group, uint64_t claimant, const builtin_interfaces::msg::Time & claim_time) -> bool;
  auto processReleaseRequest(const std::string & group, uint64_t claimant) -> bool;

  // Server communication
  auto accessMutexServer(const std::string & api_endpoint, const std::string & json_data) -> nlohmann::json;
  auto createLockJson(const std::string & group, uint64_t claimant, const builtin_interfaces::msg::Time & claim_time)
    -> std::string;
  auto createReleaseJson(const std::string & group, uint64_t claimant) -> std::string;

  // Utilities
  void loadMutexGroupsFromYaml(const std::string & yaml_file);
  void publishMutexGroupStates();
  auto getUnixTimestampMs() -> int64_t;
  auto getRobotName(uint64_t claimant) -> std::string;
};

#endif  // MUTEX_GROUP_MANAGER_HPP
