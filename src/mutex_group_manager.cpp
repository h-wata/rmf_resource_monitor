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

#include "mutex_group_manager.hpp"

namespace
{
auto mutexWriteCallback(void * contents, size_t size, size_t nmemb, void * userp) -> size_t
{
  static_cast<std::string *>(userp)->append(static_cast<char *>(contents), size * nmemb);
  return size * nmemb;
}
}  // namespace

auto MutexGroupManager::getUnixTimestampMs() -> int64_t { return this->get_clock()->now().nanoseconds() / 1000000; }

MutexGroupManager::MutexGroupManager() : Node("mutex_group_manager")
{
  // Declare parameters
  this->declare_parameter<std::string>("node_id", "mutex_manager");
  this->declare_parameter<std::string>("building_id", "");
  this->declare_parameter<std::string>("server_url", "http://127.0.0.1:5000");
  this->declare_parameter<std::string>("mutex_config_file", "");
  this->declare_parameter<int>("heartbeat_timeout_ms", 10000);
  this->declare_parameter<int>("state_publish_rate_hz", 1);
  this->declare_parameter<int>("heartbeat_check_interval_sec", 5);
  this->declare_parameter<bool>("block_on_failure", false);

  // Get parameters
  node_id_ = this->get_parameter("node_id").as_string();
  building_id_ = this->get_parameter("building_id").as_string();
  server_url_ = this->get_parameter("server_url").as_string();
  mutex_config_file_ = this->get_parameter("mutex_config_file").as_string();
  heartbeat_timeout_ms_ = this->get_parameter("heartbeat_timeout_ms").as_int();
  state_publish_rate_hz_ = this->get_parameter("state_publish_rate_hz").as_int();
  heartbeat_check_interval_sec_ = this->get_parameter("heartbeat_check_interval_sec").as_int();
  block_on_failure_ = this->get_parameter("block_on_failure").as_bool();

  // Load mutex group configuration
  if (!mutex_config_file_.empty()) {
    RCLCPP_INFO(this->get_logger(), "Loading mutex group config from: %s", mutex_config_file_.c_str());
    loadMutexGroupsFromYaml(mutex_config_file_);
  } else {
    RCLCPP_WARN(this->get_logger(), "No mutex config file specified. Mutex groups will be created dynamically.");
  }

  // Subscribe to mutex group requests
  request_subscription_ = this->create_subscription<rmf_fleet_msgs::msg::MutexGroupRequest>(
    "/mutex_group_request", 10,
    [this](rmf_fleet_msgs::msg::MutexGroupRequest::SharedPtr msg) { mutexGroupRequestCallback(msg); });

  // Subscribe to manual release requests
  manual_release_subscription_ = this->create_subscription<rmf_fleet_msgs::msg::MutexGroupManualRelease>(
    "/mutex_group_manual_release", 10,
    [this](rmf_fleet_msgs::msg::MutexGroupManualRelease::SharedPtr msg) { manualReleaseCallback(msg); });

  // Subscribe to participants for robot name resolution
  participants_subscription_ = this->create_subscription<rmf_traffic_msgs::msg::Participants>(
    "/rmf_traffic/participants", rclcpp::QoS(10).transient_local(),
    [this](rmf_traffic_msgs::msg::Participants::SharedPtr msg) { participantsCallback(msg); });

  // Publisher for mutex group states
  states_publisher_ = this->create_publisher<rmf_fleet_msgs::msg::MutexGroupStates>(
    "/mutex_group_states", rclcpp::QoS(10).transient_local());

  // Timer for periodic state publishing
  double publish_period = 1.0 / static_cast<double>(state_publish_rate_hz_);
  state_publish_timer_ =
    this->create_wall_timer(std::chrono::duration<double>(publish_period), [this]() { statePublishTimerCallback(); });

  // Timer for heartbeat checking
  heartbeat_check_timer_ = this->create_wall_timer(
    std::chrono::seconds(heartbeat_check_interval_sec_), [this]() { heartbeatCheckTimerCallback(); });

  RCLCPP_INFO(this->get_logger(), "MutexGroupManager initialized with node_id: %s", node_id_.c_str());
}

void MutexGroupManager::mutexGroupRequestCallback(const rmf_fleet_msgs::msg::MutexGroupRequest::SharedPtr msg)
{
  const std::string & group = msg->group;
  uint64_t claimant = msg->claimant;
  const auto & claim_time = msg->claim_time;

  RCLCPP_DEBUG(
    this->get_logger(), "Received mutex request: group=%s, claimant=%lu, mode=%u", group.c_str(), claimant, msg->mode);

  if (msg->mode == rmf_fleet_msgs::msg::MutexGroupRequest::MODE_LOCK) {
    processLockRequest(group, claimant, claim_time);
  } else if (msg->mode == rmf_fleet_msgs::msg::MutexGroupRequest::MODE_RELEASE) {
    processReleaseRequest(group, claimant);
  } else {
    RCLCPP_WARN(this->get_logger(), "Unknown mutex request mode: %u", msg->mode);
  }
}

void MutexGroupManager::manualReleaseCallback(const rmf_fleet_msgs::msg::MutexGroupManualRelease::SharedPtr msg)
{
  // Collect groups to release with their claimants (avoid holding lock during processReleaseRequest)
  std::vector<std::pair<std::string, uint64_t>> groups_to_release;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (const auto & mutex_group : msg->release_mutex_groups) {
      RCLCPP_INFO(this->get_logger(), "Manual release requested for group: %s", mutex_group.c_str());

      auto it = mutex_states_.find(mutex_group);
      if (it != mutex_states_.end() && it->second.claimant_ != UNCLAIMED) {
        groups_to_release.emplace_back(mutex_group, it->second.claimant_);
      }
    }
  }

  // Process releases without holding the lock
  for (const auto & [group, claimant] : groups_to_release) {
    processReleaseRequest(group, claimant);
  }
}

void MutexGroupManager::participantsCallback(const rmf_traffic_msgs::msg::Participants::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(participant_mutex_);
  participant_names_.clear();
  for (const auto & participant : msg->participants) {
    participant_names_[participant.id] = participant.description.name;
    RCLCPP_DEBUG(
      this->get_logger(), "Participant mapping: id=%lu -> name=%s", participant.id,
      participant.description.name.c_str());
  }
  RCLCPP_INFO(this->get_logger(), "Updated participant mappings: %zu entries", participant_names_.size());
}

auto MutexGroupManager::getRobotName(uint64_t claimant) -> std::string
{
  std::lock_guard<std::mutex> lock(participant_mutex_);
  auto it = participant_names_.find(claimant);
  if (it != participant_names_.end()) {
    return it->second;
  }
  // Fallback to string representation of claimant ID
  return std::to_string(claimant);
}

auto MutexGroupManager::processLockRequest(
  const std::string & group, uint64_t claimant, const builtin_interfaces::msg::Time & claim_time) -> bool
{
  // Send lock request to external server
  std::string json_data = createLockJson(group, claimant, claim_time);
  nlohmann::json response_json = accessMutexServer("registration", json_data);

  std::lock_guard<std::mutex> lock(state_mutex_);

  // Create group state if it doesn't exist
  if (mutex_states_.find(group) == mutex_states_.end()) {
    MutexGroupState state;
    state.group_name_ = group;
    state.claimant_ = UNCLAIMED;
    state.timeout_ms_ = heartbeat_timeout_ms_;
    state.last_heartbeat_ms_ = 0;
    mutex_states_[group] = state;
  }

  if (response_json.is_null()) {
    RCLCPP_ERROR(this->get_logger(), "Server communication failed for lock request: group=%s", group.c_str());
    if (!block_on_failure_) {
      // Optimistic: grant lock locally when server fails
      mutex_states_[group].claimant_ = claimant;
      mutex_states_[group].claim_time_ = claim_time;
      mutex_states_[group].last_heartbeat_ms_ = getUnixTimestampMs();
      return true;
    }
    return false;
  }

  int result = response_json.value("result", -1);

  if (result == 1) {
    RCLCPP_INFO(this->get_logger(), "Lock granted: group=%s, claimant=%lu", group.c_str(), claimant);
    mutex_states_[group].claimant_ = claimant;
    mutex_states_[group].claim_time_ = claim_time;
    mutex_states_[group].last_heartbeat_ms_ = getUnixTimestampMs();
    return true;
  }

  if (result == 2) {
    RCLCPP_WARN(this->get_logger(), "Lock denied (occupied): group=%s, claimant=%lu", group.c_str(), claimant);
    // Update heartbeat if this is the current claimant (heartbeat message)
    if (mutex_states_[group].claimant_ == claimant) {
      mutex_states_[group].last_heartbeat_ms_ = getUnixTimestampMs();
    }
    return false;
  }

  RCLCPP_ERROR(this->get_logger(), "Lock request failed: group=%s, result=%d", group.c_str(), result);
  if (!block_on_failure_) {
    // Optimistic: grant lock locally when server fails
    mutex_states_[group].claimant_ = claimant;
    mutex_states_[group].claim_time_ = claim_time;
    mutex_states_[group].last_heartbeat_ms_ = getUnixTimestampMs();
    return true;
  }
  return false;
}

auto MutexGroupManager::processReleaseRequest(const std::string & group, uint64_t claimant) -> bool
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto it = mutex_states_.find(group);
    if (it == mutex_states_.end()) {
      RCLCPP_WARN(this->get_logger(), "Release requested for unknown group: %s", group.c_str());
      return false;
    }

    if (it->second.claimant_ != claimant && it->second.claimant_ != UNCLAIMED) {
      RCLCPP_WARN(
        this->get_logger(), "Release denied: group=%s, requester=%lu, current_claimant=%lu", group.c_str(), claimant,
        it->second.claimant_);
      return false;
    }
  }

  // Send release request to external server
  std::string json_data = createReleaseJson(group, claimant);
  nlohmann::json response_json = accessMutexServer("release", json_data);

  std::lock_guard<std::mutex> lock(state_mutex_);

  if (response_json.is_null()) {
    RCLCPP_ERROR(this->get_logger(), "Server communication failed for release request: group=%s", group.c_str());
    // Release locally anyway to prevent deadlock
    mutex_states_[group].claimant_ = UNCLAIMED;
    mutex_states_[group].claim_time_ = builtin_interfaces::msg::Time();
    mutex_states_[group].last_heartbeat_ms_ = 0;
    return true;
  }

  int result = response_json.value("result", -1);

  if (result == 1 || result == 2) {
    RCLCPP_INFO(this->get_logger(), "Release successful: group=%s, claimant=%lu", group.c_str(), claimant);
    mutex_states_[group].claimant_ = UNCLAIMED;
    mutex_states_[group].claim_time_ = builtin_interfaces::msg::Time();
    mutex_states_[group].last_heartbeat_ms_ = 0;
    return true;
  }

  RCLCPP_ERROR(this->get_logger(), "Release request failed: group=%s, result=%d", group.c_str(), result);
  return false;
}

void MutexGroupManager::statePublishTimerCallback() { publishMutexGroupStates(); }

void MutexGroupManager::heartbeatCheckTimerCallback()
{
  int64_t current_time_ms = getUnixTimestampMs();

  // Collect timed-out groups (avoid holding lock during HTTP communication)
  std::vector<std::pair<std::string, uint64_t>> timed_out_groups;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (auto & [group_name, state] : mutex_states_) {
      if (state.claimant_ != UNCLAIMED && state.last_heartbeat_ms_ > 0) {
        int64_t elapsed_ms = current_time_ms - state.last_heartbeat_ms_;
        if (elapsed_ms > state.timeout_ms_) {
          RCLCPP_WARN(
            this->get_logger(), "Heartbeat timeout: group=%s, claimant=%lu, elapsed=%ldms", group_name.c_str(),
            state.claimant_, elapsed_ms);
          timed_out_groups.emplace_back(group_name, state.claimant_);

          // Clear local state immediately
          state.claimant_ = UNCLAIMED;
          state.claim_time_ = builtin_interfaces::msg::Time();
          state.last_heartbeat_ms_ = 0;
        }
      }
    }
  }

  // Send release requests to server without holding the lock
  for (const auto & [group_name, claimant] : timed_out_groups) {
    std::string json_data = createReleaseJson(group_name, claimant);
    accessMutexServer("release", json_data);
  }
}

void MutexGroupManager::publishMutexGroupStates()
{
  auto msg = rmf_fleet_msgs::msg::MutexGroupStates();

  std::lock_guard<std::mutex> lock(state_mutex_);
  for (const auto & [group_name, state] : mutex_states_) {
    rmf_fleet_msgs::msg::MutexGroupAssignment assignment;
    assignment.group = group_name;
    assignment.claimant = state.claimant_;
    assignment.claim_time = state.claim_time_;
    msg.assignments.push_back(assignment);
  }

  states_publisher_->publish(msg);
}

auto MutexGroupManager::accessMutexServer(const std::string & api_endpoint, const std::string & json_data)
  -> nlohmann::json
{
  CURL * curl;
  CURLcode res;
  std::string response_data;
  nlohmann::json response_json;

  curl = curl_easy_init();

  if (curl != nullptr) {
    std::string url = server_url_ + "/api/" + api_endpoint;
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_POSTFIELDS, json_data.c_str());
    struct curl_slist * headers = nullptr;
    headers = curl_slist_append(headers, "Content-Type: application/json");
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, mutexWriteCallback);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response_data);
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 2L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 5L);

    res = curl_easy_perform(curl);

    if (res != CURLE_OK) {
      RCLCPP_ERROR(this->get_logger(), "curl_easy_perform() failed: %s", curl_easy_strerror(res));
    } else {
      long response_code;  // NOLINT(google-runtime-int) - curl API requires long*
      curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &response_code);

      if (response_code == 200) {
        try {
          response_json = nlohmann::json::parse(response_data);
          int result = response_json.value("result", -1);

          if (result == 1) {
            RCLCPP_DEBUG(this->get_logger(), "%s: Successful", api_endpoint.c_str());
          } else {
            RCLCPP_DEBUG(this->get_logger(), "%s: Result code: %d", api_endpoint.c_str(), result);
          }
        } catch (nlohmann::json::parse_error & e) {
          RCLCPP_ERROR(this->get_logger(), "%s: Failed to parse response JSON: %s", api_endpoint.c_str(), e.what());
        }
      } else {
        RCLCPP_WARN(
          this->get_logger(), "%s: HTTP request failed with status code %ld", api_endpoint.c_str(), response_code);
      }
    }

    curl_slist_free_all(headers);
    curl_easy_cleanup(curl);
  }

  return response_json;
}

auto MutexGroupManager::createLockJson(
  const std::string & group, uint64_t claimant, const builtin_interfaces::msg::Time & /*claim_time*/) -> std::string
{
  int64_t timestamp = getUnixTimestampMs();
  nlohmann::json json_obj;
  json_obj["api"] = "Registration";
  json_obj["bldg_id"] = building_id_;
  json_obj["resource_id"] = group;
  json_obj["robot_id"] = getRobotName(claimant);
  json_obj["timeout"] = 0;
  json_obj["request_id"] = "";
  json_obj["timestamp"] = timestamp;
  return json_obj.dump();
}

auto MutexGroupManager::createReleaseJson(const std::string & group, uint64_t claimant) -> std::string
{
  int64_t timestamp = getUnixTimestampMs();
  nlohmann::json json_obj;
  json_obj["api"] = "Release";
  json_obj["bldg_id"] = building_id_;
  json_obj["resource_id"] = group;
  json_obj["robot_id"] = getRobotName(claimant);
  json_obj["request_id"] = "";
  json_obj["timestamp"] = timestamp;
  return json_obj.dump();
}

void MutexGroupManager::loadMutexGroupsFromYaml(const std::string & yaml_file)
{
  try {
    YAML::Node config = YAML::LoadFile(yaml_file);

    // Load default timeout if specified
    int64_t default_timeout_ms = heartbeat_timeout_ms_;
    if (config["defaults"] && config["defaults"]["timeout_ms"]) {
      default_timeout_ms = config["defaults"]["timeout_ms"].as<int64_t>();
    }

    // Load mutex groups
    if (config["mutex_groups"]) {
      for (const auto & group : config["mutex_groups"]) {
        MutexGroupState state;
        state.group_name_ = group["group_name"].as<std::string>();
        state.claimant_ = UNCLAIMED;
        state.timeout_ms_ = group["timeout_ms"] ? group["timeout_ms"].as<int64_t>() : default_timeout_ms;
        state.last_heartbeat_ms_ = 0;

        mutex_states_[state.group_name_] = state;
        RCLCPP_INFO(
          this->get_logger(), "Loaded mutex group: %s (timeout: %ldms)", state.group_name_.c_str(), state.timeout_ms_);
      }
    }

    RCLCPP_INFO(this->get_logger(), "Loaded %zu mutex groups from config", mutex_states_.size());
  } catch (const YAML::Exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Failed to load YAML file: %s", e.what());
  }
}

auto main(int argc, char ** argv) -> int
{
  // Initialize curl globally (must be called before any curl_easy_init)
  curl_global_init(CURL_GLOBAL_DEFAULT);

  rclcpp::init(argc, argv);
  auto node = std::make_shared<MutexGroupManager>();
  rclcpp::spin(node);
  rclcpp::shutdown();

  // Cleanup curl global resources
  curl_global_cleanup();
  return 0;
}
