# rmf_resource_monitor

ROS 2 nodes for accessing a **Resource Management Server** and using its results for Open-RMF fleet coordination.

This package provides two nodes:
- **resource_monitor_node**: Uses server results for publishing obstacle information based on robot position
- **mutex_group_manager_node**: Manages Open-RMF mutex groups via external server for path/waypoint exclusion control

## Overview

See [here](https://github.com/sbgisen/resource_management_server?tab=readme-ov-file#about-resource-management-server) for explanation on Resource Management Server.

In this repository, we provide a ROS 2 node that accesses the Resource Management Server and uses its results for publishing obstacle information for the Open-RMF fleets to use.

The following are some example movies showing RViz visualization of the obstacle information published by this node. 2 robots (both operated by separate Open-RMF systems) are trying to pass a "resource" (made to look like a narrow aisle).

<table>
  <tr>
    <td><img src=".readme/oncoming_robot.gif" alt="oncoming_robot" width="400"></td>
    <td><img src=".readme/stop_due_to_registration_failure.gif" alt="stop_due_to_registration_failure" width="400"></td>
  </tr>
  <tr>
    <td align="center">(RMF A) Nothing is shown when resource is successfully registered</td>
    <td align="center">(RMF B) Obstacle appears when registration fails</td>
  </tr>
  <tr>
    <td><img src=".readme/resume_by_registration_success.gif" alt="resume_by_registration_success" width="400"></td>
    <td><img src=".readme/real_movement.gif" alt="real_movement" width="400"></td>
  </tr>
  <tr>
    <td align="center">(RMF B) Obstacle disappears when registration succeeds</td>
    <td align="center">Actual Movement (White one works on RMF A, Black one on RMF B)</td>
  </tr>
</table>

The obstacle appears and the lanes are blocked for the robot on the right side when the other robot (the one coming from the left side) registers for the resource first. The obstacle disappears when the other robot finishes passing the resource and releases it. Internally, the robot on the right side is trying to register for the resource but fails due to the other robot's registration. It tries to register again and again until it succeeds.

## Related Repositories

- [rmf_obstacles](https://github.com/open-rmf/rmf_obstacle)

  Collection of ROS 2 packages for obstacle detection and publishing their info for the Open-RMF fleets to use.

- [resource_management_server](https://github.com/sbgisen/resource_management_server)

  Sample implementation of a Resource Management Server. Can be used for testing basic functionalities.

## Sample Experiment with Resource Management Server

### Preparation

#### Prepare Resource Management Server and its Configuration

Here we will use the sample implementation repository described above.
Follow the instructions written inside its [README](https://github.com/sbgisen/resource_management_server/blob/develop/README.md).

Note that the Resource Management Server is independent of the ROS 2 environment, including the map coordinates used by the Open-RMF system.

The config file created here will be referred to as **Config File A** hereinafter.

#### Create a Resource Configuration File

Next, create a list of the target building's resource info containing the Open-RMF's map coordinate based values of the resource positions. See [sample_resource_list.yaml](config/sample_resource_list.yaml) for an example. Make sure the `resource_id` values matches the ones used inside Config File A.

The configuration file created at this step will be used by the `rmf_resource_monitor` node and is tied with the Robot's fleet management system (which means that this file should differ among separate management systems).

The config file created here will be referred to as **Config File B** hereinafter.

>[!Note]
The actual definition of resources is yet to be defined by RFA. This configuration file is a temporary solution for testing purposes.

### Create a Parameter Configuration File

>[!Note]
Currently the `rmf_resource_monitor` node can handle only one robot at a time. Multiple nodes are necessary for multiple robots.

Create a settings file for the `rmf_resource_monitor` node. See [sample_rosparams.yaml](config/sample_rosparams.yaml) for an example.

Parameter explanations

- `robot_id`: The robot's ID. This should match the one used by the fleet management system (i.e. `name` value used to pass fleet states inside Open-RMF). Right now, this can be any string as long as it is unique among all systems using the same Resource Management Server. In real use cases, these IDs should be given by the Resource Management Server's administrator.

- `building_id`: The building's ID. Make sure it matches the one used for the targeted resources inside Config File A. The Resource Management Server will accept registrations only when the requested `building_id` and `resource_id` matches the one managed by the server. In real use cases, this should be an ID given by the Resource Management Server's administrator.

- `server_url`: The URL of the Resource Management Server. In real use cases, this should be an URL given by the Resource Management Server's administrator. Authentication is not supported yet.

- `resource_config_file`: The absolute path to Config File B.

- `resource_registration_distance`: The distance (meters) from the resource where the robot should register to the server. The robot will try to register to the server when it is at or within this distance from the resource. This should be set to a value that is appropriate for the robot's speed and the server's response time. Defaults to `3.4`. This value is also configurable for each resource inside Config File B. The values inside Config File B will be used if they are set and valid.

- `resource_release_distance`: The distance (meters) from the resource where the robot should release the resource. The robot will release the resource when it is at or beyond this distance from the resource. This should be set to a value that is larger than `resource_registration_distance` to avoid the robot registering and releasing the resource repeatedly. Defaults to `4.0`. This value is also configurable for each resource inside Config File B. The values inside Config File B will be used if they are set and valid.

- `block_on_failure`: If `true`, the node will publish obstacle message of the targeted resource when the robot cannot access the Resource Management Server. Defaults to `false`. This depends on whether you want to prevent the robot from passing the resource when the server is unaccessible.

The config file created here will be referred to as **Config File C** hereinafter.

### Prepare Open-RMF Traffic

Prepare the Open-RMF Traffic using the official Traffic Editor.
Make sure that the lanes and nodes are set up so that it can correctly block and unblock lanes when the obstacle messages are published.

>[!Note]
Discussion on how to select appropriate waiting points is still ongoing. Guidelines will be provided in the future by RFA.

### Add Lane Blocking Support to Fleet Adapter

The `lane_blocker_node` from the [rmf_obstacle](https://github.com/open-rmf/rmf_obstacle) repository will be responsible for publishing lane closure messages when obstacle messages are caught.

The lane request messages from the `lane_blocker_node` needs to be handled by your fleet's Fleet Adapter. Make sure to open and close lanes depending on the messages. See [this Fleet Adapter implementation](https://github.com/open-rmf/rmf_demos/blob/95b7335068bab6b31fcaeb6bdd582b2492fddfa0/rmf_demos_fleet_adapter/rmf_demos_fleet_adapter/fleet_adapter.py#L423-L495) for an example.

>[!Note]
Currently, the above implementation is usually not included in Fleet Adapters derived from the Open-RMF's [`fleet_adapter_template` package](https://github.com/open-rmf/fleet_adapter_template). The above is what we follow in our current implementation but there might be better ways to handle this.

### Clone and Build packages

```bash
cd ~/rmf_ws/src
git clone https://github.com/open-rmf/rmf_obstacle
git clone https://github.com/sbgisen/rmf_resource_monitor
# Run the following command if you are not using the OAK-D camera
# touch rmf_obstacle/rmf_human_detector_oakd/COLCON_IGNORE
cd ~/rmf_ws
rosdep install -yr --from-paths . --ignore-src
colcon build
source install/setup.bash
```

## Running the System

1. Run the Resource Management Server

    Make sure the machine running the server is accessible from the machine running the `rmf_resource_monitor` node.

    ```bash
    cd ~/workspace/resource_management_server/resource_management_server
    export RESOURCE_YAML_PATH=/path/to/config_file_A.yaml
    flask run --host=0.0.0.0 --port=5000
    ```

2. Launch your Open-RMF demo environment

    This depends on how you set up your Open-RMF environment. Make sure the robot's fleet management system is running.

3. Run the `lane_blocker_node`

    Run the `lane_blocker_node` if it is not launched at the previous step.

    ```bash
    ros2 run rmf_obstacle_ros2 lane_blocker_node --ros-args -p lane_closure_threshold:=1 -p speed_limit_threshold:=1 -p continuous_checker:=true
    ```

4. Run the `rmf_resource_monitor` node

    ```bash
    ros2 launch rmf_resource_monitor rmf_resource_monitor.launch.py param_file:=<path to Config File C>
    ```

5. Run whatever task available

    The following is an example line using the `dispatch_go_to_place` task from the [`rmf_demos_tasks` package](https://github.com/open-rmf/rmf_demos/tree/main/rmf_demos_tasks). Replace `<destination_name>`, `<robot_name>`, and `<fleet_name>` with the values used inside your Open-RMF environment.

    ```bash
    ros2 run rmf_demos_tasks dispatch_go_to_place -p <destination_name> -R <robot_name> -F <fleet_name>
    ```

6. (For testing behaviors) Register to a resource using a dummy robot ID

    If you want to test a situation where another system/robot has registered a certain resource before your robot, you can use the following example command to register to a resource using a dummy robot ID. Replace server URL if necessary.

    ```bash
    curl -X POST http://127.0.0.1:5000/api/registration -H "Content-Type: application/json" -d '{
    "api": "Registration",
    "robot_id": "dummy_robot_id",
    "bldg_id" : "<building_id>",
    "resource_id": "<resource_id>",
    "timeout" : 0,
    "request_id": "12345",
    "timestamp": 1725962117942
    }'
    ```

    Make sure the `timestamp` value is the actual time or the request will be rejected. `request_id` can be any string.

    To unregister, wait until `max_expiration_time` for the resource passes or use the following command.

    ```bash
    curl -X POST http://127.0.0.1:5000/api/release -H "Content-Type: application/json" -d '{
    "api": "Release",
    "bldg_id" : "<building_id>",
    "robot_id": "dummy_robot_id",
    "resource_id": "<resource_id>",
    "timeout" : 0,
    "request_id": "12345",
    "timestamp": 1725962117942
    }'
    ```

## Mutex Group Manager

The `mutex_group_manager_node` provides an alternative to Open-RMF's built-in mutex supervisor by delegating mutex group management to an external server. This enables centralized coordination across multiple RMF systems.

### Overview

Unlike the position-based `resource_monitor_node`, the mutex group manager works with Open-RMF's native mutex group messages (`MutexGroupRequest`). It acts as an intermediary between fleet adapters and an external mutex management server.

### ROS 2 Topics

| Direction | Topic Name | Message Type | Description |
|-----------|------------|--------------|-------------|
| Subscribe | `/mutex_group_request` | `rmf_fleet_msgs/MutexGroupRequest` | Lock/Release requests from fleet adapters |
| Subscribe | `/mutex_group_manual_release` | `rmf_fleet_msgs/MutexGroupManualRelease` | Manual release requests from operators |
| Publish | `/mutex_group_states` | `rmf_fleet_msgs/MutexGroupStates` | Current state of all mutex groups |

### Server API Endpoints

The node communicates with the external server using the following endpoints:

#### POST `/api/mutex/lock`

Request JSON:
```json
{
  "api": "MutexLock",
  "bldg_id": "building_001",
  "group": "elevator_A_waiting",
  "claimant": 12345,
  "claim_time": {"sec": 1705234567, "nanosec": 123456789},
  "timestamp": 1705234567890
}
```

Response JSON:
```json
{
  "result": 1,
  "group": "elevator_A_waiting",
  "claimant": 12345
}
```

Result codes:
- `1`: Lock granted
- `2`: Lock denied (already occupied by another claimant)
- `3`: Invalid group name
- `-1`: Server error

#### POST `/api/mutex/release`

Request JSON:
```json
{
  "api": "MutexRelease",
  "bldg_id": "building_001",
  "group": "elevator_A_waiting",
  "claimant": 12345,
  "timestamp": 1705234567890
}
```

Response JSON:
```json
{
  "result": 1,
  "group": "elevator_A_waiting"
}
```

### Configuration

#### Parameter File

See [sample_mutex_params.yaml](config/sample_mutex_params.yaml) for an example.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `node_id` | `"mutex_manager"` | Node identifier for logging |
| `building_id` | `""` | Building ID sent to server |
| `server_url` | `"http://127.0.0.1:5000"` | Mutex management server URL |
| `mutex_config_file` | `""` | Path to mutex group definition YAML |
| `heartbeat_timeout_ms` | `10000` | Timeout for heartbeat (ms) |
| `state_publish_rate_hz` | `1` | Rate for publishing mutex states |
| `heartbeat_check_interval_sec` | `5` | Interval for checking timeouts |
| `block_on_failure` | `false` | Deny locks when server is unavailable |

#### Mutex Group Definition File

See [sample_mutex_group_list.yaml](config/sample_mutex_group_list.yaml) for an example.

```yaml
defaults:
  timeout_ms: 30000

mutex_groups:
  - group_name: "elevator_A_waiting"
    timeout_ms: 30000
  - group_name: "narrow_corridor_1F"
    timeout_ms: 60000
```

### Running the Mutex Group Manager

```bash
ros2 launch rmf_resource_monitor mutex_group_manager.launch.py \
  param_file:=/path/to/mutex_params.yaml
```

### Testing

```bash
# Check topics
ros2 topic list | grep mutex

# Monitor mutex states
ros2 topic echo /mutex_group_states

# Send a lock request
ros2 topic pub --once /mutex_group_request rmf_fleet_msgs/msg/MutexGroupRequest \
  "{group: 'elevator_A_waiting', claimant: 12345, claim_time: {sec: 0, nanosec: 0}, mode: 1}"

# Send a release request (mode: 0)
ros2 topic pub --once /mutex_group_request rmf_fleet_msgs/msg/MutexGroupRequest \
  "{group: 'elevator_A_waiting', claimant: 12345, claim_time: {sec: 0, nanosec: 0}, mode: 0}"
```
