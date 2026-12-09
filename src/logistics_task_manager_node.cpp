#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <future>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include "gazebo_msgs/srv/get_entity_state.hpp"
#include "gazebo_msgs/srv/set_entity_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "moveit_msgs/action/move_group.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "moveit_msgs/msg/constraints.hpp"
#include "moveit_msgs/msg/joint_constraint.hpp"
#include "moveit_msgs/srv/get_position_ik.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace diff_drive_lab {

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Pose3D {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
};

struct LogisticsOrder {
  std::string raw_order;
  std::string pickup_station;  // "Rack_A", "Rack_B", or "HOME"
  std::string box_entity;      // "target_box_1", "target_box_2", or ""
  Pose2D pickup_dock;
  Pose3D drop_slot;
};

class LogisticsTaskManagerNode : public rclcpp::Node {
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using MoveGroup = moveit_msgs::action::MoveGroup;
  using GetPositionIK = moveit_msgs::srv::GetPositionIK;
  using GetEntityState = gazebo_msgs::srv::GetEntityState;
  using SetEntityState = gazebo_msgs::srv::SetEntityState;

  LogisticsTaskManagerNode() : Node("logistics_task_manager") {
    // Core parameters
    robot_entity_ = this->declare_parameter<std::string>("robot_entity", "u_shaped_ammr");
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    tcp_frame_ = this->declare_parameter<std::string>("tcp_frame", "gripper_tcp_link");
    order_topic_ = this->declare_parameter<std::string>("order_topic", "/logistics/order");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "/logistics/status");

    // Pick/place backend: "logical" (Milestone 3) or "moveit" (Milestone 4 UR5e)
    pick_place_mode_ = this->declare_parameter<std::string>("pick_place_mode", "moveit");
    keep_box_attached_ = this->declare_parameter<bool>("keep_box_attached", false);
    return_home_after_drop_ = this->declare_parameter<bool>("return_home_after_drop", false);

    // MoveIt 2 group & timing settings
    arm_group_name_ = this->declare_parameter<std::string>("arm_group_name", "ur_manipulator");
    gripper_group_name_ = this->declare_parameter<std::string>("gripper_group_name", "gripper");
    arm_vel_scale_ = this->declare_parameter<double>("arm_velocity_scaling", 0.5);
    arm_acc_scale_ = this->declare_parameter<double>("arm_acceleration_scaling", 0.5);

    // Cargo deck placement offset in base_link frame
    cargo_deck_offset_x_ = this->declare_parameter<double>("cargo_deck_offset_x", 0.0);
    cargo_deck_offset_y_ = this->declare_parameter<double>("cargo_deck_offset_y", 0.10);
    cargo_deck_offset_z_ = this->declare_parameter<double>("cargo_deck_offset_z", 0.420);

    load_dwell_sec_ = this->declare_parameter<double>("load_dwell_sec", 1.0);
    unload_dwell_sec_ = this->declare_parameter<double>("unload_dwell_sec", 1.0);
    nav_timeout_sec_ = this->declare_parameter<double>("nav_timeout_sec", 90.0);

    // Docking poses (x, y, yaw_rad)
    home_pose_ = declarePose2D("dock_poses.home", {0.0, 0.0, 0.0});
    rack_a_dock_ = declarePose2D("dock_poses.rack_a", {-2.50, 2.40, -M_PI / 2.0});
    rack_b_dock_ = declarePose2D("dock_poses.rack_b", {2.50, 2.40, -M_PI / 2.0});
    drop_station_dock_ = declarePose2D("dock_poses.drop_station", {3.00, -2.30, M_PI / 2.0});

    // Drop slots on Drop_Station deck (comfortable UR5e reach ~0.72m from arm_mount_link)
    drop_slot_a_ = declarePose3D("drop_slots.target_box_1", {2.75, -3.22, 0.685, 0.0});
    drop_slot_b_ = declarePose3D("drop_slots.target_box_2", {3.25, -3.22, 0.685, 0.0});

    arm_joint_names_ = {
        "ur_shoulder_pan_joint", "ur_shoulder_lift_joint", "ur_elbow_joint",
        "ur_wrist_1_joint",      "ur_wrist_2_joint",       "ur_wrist_3_joint"};
    gripper_joint_names_ = {"gripper_left_finger_joint", "gripper_right_finger_joint"};

    home_stow_joints_ = {0.0, -1.70, 1.80, -1.67, -1.5708, 0.0};
    // Mid-bay carry waypoints (wrist Z ~1.44m, TCP Z ~1.23m): safely below Rack Tier 2
    // (Z=1.57m) when entering rack bays and above cargo_deck/front_tower during transit
    ready_rack_joints_ = {3.1416, -1.5708, 1.90, -1.90, -1.5708, 0.0};
    ready_deck_joints_ = {0.0, -1.70, 1.60, -1.47, -1.5708, 0.0};

    // TF2 buffer & listener for live base_link -> gripper_tcp_link lookup
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Reentrant callback group for all action/service clients & sync timers
    client_cb_group_ =
        this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    nav_action_client_ = rclcpp_action::create_client<NavigateToPose>(
        this, "navigate_to_pose", client_cb_group_);
    move_group_client_ = rclcpp_action::create_client<MoveGroup>(
        this, "move_action", client_cb_group_);
    ik_client_ = this->create_client<GetPositionIK>(
        "/compute_ik", rmw_qos_profile_services_default, client_cb_group_);
    get_state_client_ = this->create_client<GetEntityState>(
        "/gazebo/get_entity_state", rmw_qos_profile_services_default, client_cb_group_);
    set_state_client_ = this->create_client<SetEntityState>(
        "/gazebo/set_entity_state", rmw_qos_profile_services_default, client_cb_group_);

    status_pub_ = this->create_publisher<std_msgs::msg::String>(status_topic_, 10);
    attach_pub_ = this->create_publisher<std_msgs::msg::String>(
        "/ammr/cargo_attach", rclcpp::QoS(10).reliable());
    collision_obj_pub_ = this->create_publisher<moveit_msgs::msg::CollisionObject>(
        "/collision_object", 10);
    order_sub_ = this->create_subscription<std_msgs::msg::String>(
        order_topic_, 10,
        std::bind(&LogisticsTaskManagerNode::orderCallback, this, std::placeholders::_1));
    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        std::bind(&LogisticsTaskManagerNode::jointStateCallback, this, std::placeholders::_1));

    // 20 Hz timer keeps box synced to gripper_tcp_link during MoveIt pick/lift/place,
    // or to cargo_deck during transit when keep_box_attached=true
    sync_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&LogisticsTaskManagerNode::boxSyncCallback, this),
        client_cb_group_);

    worker_thread_ = std::thread(&LogisticsTaskManagerNode::orderWorkerLoop, this);

    publishStatus("IDLE");
    RCLCPP_INFO(
        this->get_logger(),
        "LogisticsTaskManagerNode ready. Listening on '%s' "
        "(orders: 'Rack_A'/'target_box_1', 'Rack_B'/'target_box_2', 'HOME'; "
        "pick_place_mode='%s', keep_box_attached=%s)",
        order_topic_.c_str(), pick_place_mode_.c_str(),
        keep_box_attached_ ? "true" : "false");
  }

  ~LogisticsTaskManagerNode() override {
    shutting_down_.store(true);
    queue_cv_.notify_all();
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
  }

private:
  Pose2D declarePose2D(const std::string &prefix, const Pose2D &defaults) {
    Pose2D p;
    p.x = this->declare_parameter<double>(prefix + ".x", defaults.x);
    p.y = this->declare_parameter<double>(prefix + ".y", defaults.y);
    p.yaw = this->declare_parameter<double>(prefix + ".yaw", defaults.yaw);
    return p;
  }

  Pose3D declarePose3D(const std::string &prefix, const Pose3D &defaults) {
    Pose3D p;
    p.x = this->declare_parameter<double>(prefix + ".x", defaults.x);
    p.y = this->declare_parameter<double>(prefix + ".y", defaults.y);
    p.z = this->declare_parameter<double>(prefix + ".z", defaults.z);
    p.yaw = this->declare_parameter<double>(prefix + ".yaw", defaults.yaw);
    return p;
  }

  static std::string normalizeToken(std::string s) {
    auto not_space = [](unsigned char ch) { return !std::isspace(ch); };
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), not_space));
    s.erase(std::find_if(s.rbegin(), s.rend(), not_space).base(), s.end());
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return s;
  }

  void publishStatus(const std::string &state) {
    std_msgs::msg::String msg;
    msg.data = state;
    status_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "[STATUS] %s", state.c_str());
  }

  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(js_mutex_);
    latest_joint_state_ = *msg;
    has_joint_state_ = true;
  }

  void orderCallback(const std_msgs::msg::String::SharedPtr msg) {
    const std::string key = normalizeToken(msg->data);
    LogisticsOrder order;
    order.raw_order = msg->data;

    if (key == "rack_a" || key == "target_box_1" || key == "box1" || key == "a") {
      order.pickup_station = "Rack_A";
      order.box_entity = "target_box_1";
      order.pickup_dock = rack_a_dock_;
      order.drop_slot = drop_slot_a_;
    } else if (key == "rack_b" || key == "target_box_2" || key == "box2" || key == "b") {
      order.pickup_station = "Rack_B";
      order.box_entity = "target_box_2";
      order.pickup_dock = rack_b_dock_;
      order.drop_slot = drop_slot_b_;
    } else if (key == "home") {
      order.pickup_station = "HOME";
      order.box_entity = "";
      order.pickup_dock = home_pose_;
    } else {
      RCLCPP_WARN(
          this->get_logger(),
          "Unsupported order '%s'. Supported: Rack_A (target_box_1), Rack_B (target_box_2), HOME",
          msg->data.c_str());
      publishStatus("REJECTED_ORDER (" + msg->data + ")");
      return;
    }

    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      order_queue_.push(order);
    }
    RCLCPP_INFO(this->get_logger(), "Queued order: %s -> %s",
                order.pickup_station.c_str(),
                order.box_entity.empty() ? "return home" : order.box_entity.c_str());
    queue_cv_.notify_one();
  }

  void orderWorkerLoop() {
    while (rclcpp::ok() && !shutting_down_.load()) {
      LogisticsOrder current_order;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_cv_.wait(lock, [this]() {
          return shutting_down_.load() || !rclcpp::ok() || !order_queue_.empty();
        });
        if (shutting_down_.load() || !rclcpp::ok()) {
          break;
        }
        current_order = order_queue_.front();
        order_queue_.pop();
      }

      processOrder(current_order);
    }
  }

  void processOrder(const LogisticsOrder &order) {
    if (order.pickup_station == "HOME") {
      publishStatus("NAVIGATING_HOME");
      if (navigateToPose(home_pose_, "HOME")) {
        publishStatus("ARRIVED_HOME");
      } else {
        publishStatus("FAILED_NAV_HOME");
      }
      publishStatus("IDLE");
      return;
    }

    // Step 1: Autonomous Nav2 navigation to target rack docking pose
    publishStatus("NAVIGATING_TO_PICKUP (" + order.pickup_station + ")");
    if (!navigateToPose(order.pickup_dock, order.pickup_station)) {
      publishStatus("ORDER_FAILED_NAV_PICKUP (" + order.pickup_station + ")");
      publishStatus("IDLE");
      return;
    }

    // Step 2: Pick target box from shelf and load onto AMMR cargo_deck
    publishStatus("LOADING_CARGO (" + order.box_entity + ")");
    if (!executePickAction(order)) {
      detachBox(order.box_entity);
      setHeldBox("");
      setCarryingBox("");
      publishStatus("ORDER_FAILED_LOADING (" + order.box_entity + ")");
      publishStatus("IDLE");
      return;
    }

    // Step 3: Autonomous Nav2 navigation to Drop_Station docking pose
    publishStatus("NAVIGATING_TO_DROP (Drop_Station)");
    if (!navigateToPose(drop_station_dock_, "Drop_Station")) {
      detachBox(order.box_entity);
      setCarryingBox("");
      publishStatus("ORDER_FAILED_NAV_DROP (" + order.box_entity + ")");
      publishStatus("IDLE");
      return;
    }

    // Step 4: Unload target box onto Drop_Station receiving deck
    publishStatus("UNLOADING_CARGO (" + order.box_entity + ")");
    if (!executePlaceAction(order)) {
      detachBox(order.box_entity);
      setHeldBox("");
      setCarryingBox("");
      publishStatus("ORDER_FAILED_UNLOADING (" + order.box_entity + ")");
      publishStatus("IDLE");
      return;
    }

    publishStatus("ORDER_COMPLETED (" + order.pickup_station + " -> Drop_Station : " +
                  order.box_entity + ")");

    if (return_home_after_drop_) {
      publishStatus("RETURNING_HOME");
      navigateToPose(home_pose_, "HOME");
    }

    publishStatus("IDLE");
  }

  // ===========================================================================
  // Nav2 Autonomous Navigation
  // ===========================================================================
  bool navigateToPose(const Pose2D &target, const std::string &label) {
    if (!nav_action_client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(this->get_logger(),
                   "Nav2 action server 'navigate_to_pose' not available!");
      return false;
    }

    NavigateToPose::Goal goal_msg;
    goal_msg.pose.header.frame_id = map_frame_;
    goal_msg.pose.header.stamp = this->get_clock()->now();
    goal_msg.pose.pose.position.x = target.x;
    goal_msg.pose.pose.position.y = target.y;
    goal_msg.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, target.yaw);
    goal_msg.pose.pose.orientation.x = q.x();
    goal_msg.pose.pose.orientation.y = q.y();
    goal_msg.pose.pose.orientation.z = q.z();
    goal_msg.pose.pose.orientation.w = q.w();

    RCLCPP_INFO(this->get_logger(),
                "Sending Nav2 goal [%s]: x=%.2f, y=%.2f, yaw=%.1f deg",
                label.c_str(), target.x, target.y, target.yaw * 180.0 / M_PI);

    auto send_future = nav_action_client_->async_send_goal(goal_msg);
    if (send_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
      RCLCPP_ERROR(this->get_logger(), "Timed out sending Nav2 goal [%s].", label.c_str());
      return false;
    }

    auto goal_handle = send_future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(this->get_logger(), "Nav2 goal [%s] was rejected.", label.c_str());
      return false;
    }

    auto result_future = nav_action_client_->async_get_result(goal_handle);
    const auto timeout_ms =
        std::chrono::milliseconds(static_cast<int64_t>(nav_timeout_sec_ * 1000.0));
    const auto deadline = std::chrono::steady_clock::now() + timeout_ms;

    while (rclcpp::ok() && !shutting_down_.load()) {
      if (result_future.wait_for(std::chrono::milliseconds(200)) ==
          std::future_status::ready) {
        auto wrapped_result = result_future.get();
        if (wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(this->get_logger(), "Arrived at [%s] successfully.", label.c_str());
          return true;
        }
        RCLCPP_ERROR(this->get_logger(), "Nav2 goal [%s] failed (code=%d).",
                     label.c_str(), static_cast<int>(wrapped_result.code));
        return false;
      }

      if (std::chrono::steady_clock::now() > deadline) {
        RCLCPP_ERROR(this->get_logger(),
                     "Nav2 goal [%s] timed out after %.1fs. Canceling.",
                     label.c_str(), nav_timeout_sec_);
        nav_action_client_->async_cancel_goal(goal_handle);
        return false;
      }
    }
    return false;
  }

  // ===========================================================================
  // Pick & Place Dispatch ("logical" vs "moveit")
  // ===========================================================================
  bool executePickAction(const LogisticsOrder &order) {
    if (pick_place_mode_ == "moveit") {
      return executeMoveItPick(order);
    }
    // Logical fallback (Milestone 3)
    sleepSeconds(load_dwell_sec_ * 0.5);
    if (!placeBoxOnCargoDeck(order.box_entity)) {
      return false;
    }
    setCarryingBox(order.box_entity);
    sleepSeconds(load_dwell_sec_ * 0.5);
    return true;
  }

  bool executePlaceAction(const LogisticsOrder &order) {
    if (pick_place_mode_ == "moveit") {
      return executeMoveItPlace(order);
    }
    // Logical fallback (Milestone 3)
    setCarryingBox("");
    sleepSeconds(unload_dwell_sec_ * 0.5);
    if (!setEntityWorldPose(order.box_entity, order.drop_slot)) {
      return false;
    }
    sleepSeconds(unload_dwell_sec_ * 0.5);
    return true;
  }

  void publishStationCollisionBox(const std::string &id, double x_in_base,
                                  double y_in_base, double z_center,
                                  double size_x, double size_y, double size_z,
                                  bool add) {
    moveit_msgs::msg::CollisionObject co;
    co.header.frame_id = base_frame_;
    co.header.stamp = this->get_clock()->now();
    co.id = id;
    if (add) {
      co.operation = moveit_msgs::msg::CollisionObject::ADD;
      shape_msgs::msg::SolidPrimitive prim;
      prim.type = shape_msgs::msg::SolidPrimitive::BOX;
      prim.dimensions = {size_x, size_y, size_z};
      geometry_msgs::msg::Pose pose;
      pose.position.x = x_in_base;
      pose.position.y = y_in_base;
      pose.position.z = z_center;
      pose.orientation.w = 1.0;
      co.primitives.push_back(prim);
      co.primitive_poses.push_back(pose);
    } else {
      co.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    }
    collision_obj_pub_->publish(co);
    sleepSeconds(0.15);
  }

  // ===========================================================================
  // Milestone 4: MoveIt 2 UR5e Pick-and-Place Sequences
  // ===========================================================================
  bool executeMoveItPick(const LogisticsOrder &order) {
    // 1. Compute live box position in robot base_link frame
    tf2::Vector3 box_in_base;
    if (!getEntityPositionInBase(order.box_entity, box_in_base)) {
      return false;
    }
    RCLCPP_INFO(this->get_logger(),
                "[MoveIt Pick] '%s' in %s = (%.3f, %.3f, %.3f)",
                order.box_entity.c_str(), base_frame_.c_str(),
                box_in_base.x(), box_in_base.y(), box_in_base.z());

    // Register BOTH Tier 1 lower shelf (Z: 0.0~0.64m) and Tier 2 upper shelf
    // (Z: 1.55~1.63m) in MoveIt PlanningScene so OMPL enters cleanly through the
    // open bay without brushing either shelf
    publishStationCollisionBox("docked_rack_shelf", box_in_base.x() - 0.22,
                               box_in_base.y(), 0.32, 0.80, 2.00, 0.64, true);
    publishStationCollisionBox("docked_rack_tier2", box_in_base.x() - 0.22,
                               box_in_base.y(), 1.59, 0.84, 2.00, 0.08, true);

    bool ok = false;
    do {
      if (!moveGripper(0.0)) break;
      if (!moveArmToJointTarget(ready_rack_joints_, "ready_rack")) break;

      if (!moveArmToTcpPose(box_in_base.x(), box_in_base.y(), box_in_base.z() + 0.16,
                            "rack_pre_grasp", ready_rack_joints_)) break;
      if (!moveArmToTcpPose(box_in_base.x(), box_in_base.y(), box_in_base.z() + 0.04,
                            "rack_grasp", ready_rack_joints_)) break;

      if (!moveGripper(0.022)) break;
      // Lock box rigidly to ur_wrist_3_link inside Gazebo (1000 Hz, full 6-DOF rotation)
      attachBoxToLink(order.box_entity, "ur_wrist_3_link");
      sleepSeconds(0.15);

      if (!moveArmToTcpPose(box_in_base.x(), box_in_base.y(), box_in_base.z() + 0.18,
                            "rack_lift", ready_rack_joints_)) break;
      if (!moveArmToJointTarget(ready_rack_joints_, "ready_rack_carry")) break;
      if (!moveArmToJointTarget(ready_deck_joints_, "ready_deck_carry")) break;

      if (!moveArmToTcpPose(cargo_deck_offset_x_, 0.11,
                            cargo_deck_offset_z_ + 0.22, "deck_pre_place",
                            ready_deck_joints_)) break;
      if (!moveArmToTcpPose(cargo_deck_offset_x_, 0.11,
                            cargo_deck_offset_z_ + 0.045, "deck_place",
                            ready_deck_joints_)) break;

      detachBox(order.box_entity);
      if (!moveGripper(0.0)) break;
      sleepSeconds(0.35);  // Let box settle naturally onto cargo_deck under gravity
      if (keep_box_attached_) {
        attachBoxToLink(order.box_entity, "base_footprint");
      }

      moveArmToTcpPose(cargo_deck_offset_x_, 0.11,
                       cargo_deck_offset_z_ + 0.22, "deck_retreat", ready_deck_joints_);
      ok = moveArmToJointTarget(home_stow_joints_, "home_stow");
    } while (false);

    publishStationCollisionBox("docked_rack_shelf", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false);
    publishStationCollisionBox("docked_rack_tier2", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false);
    return ok;
  }

  bool executeMoveItPlace(const LogisticsOrder &order) {
    setCarryingBox("");
    detachBox(order.box_entity);
    sleepSeconds(0.15);

    // 1. Locate carried box on cargo_deck in live base_link frame
    tf2::Vector3 box_in_base;
    if (!getEntityPositionInBase(order.box_entity, box_in_base)) {
      return false;
    }

    // 2. Compute Drop_Station target slot in live base_link frame
    tf2::Vector3 drop_in_base;
    if (!worldPointToBase(
            tf2::Vector3(order.drop_slot.x, order.drop_slot.y, order.drop_slot.z),
            drop_in_base)) {
      return false;
    }
    RCLCPP_INFO(this->get_logger(),
                "[MoveIt Place] box_on_deck=(%.3f, %.3f, %.3f) -> drop_slot_in_base=(%.3f, %.3f, %.3f)",
                box_in_base.x(), box_in_base.y(), box_in_base.z(),
                drop_in_base.x(), drop_in_base.y(), drop_in_base.z());

    // Register docked Drop_Station table (Z: 0.0~0.59m) in MoveIt PlanningScene
    publishStationCollisionBox("docked_drop_table", drop_in_base.x() - 0.28,
                               0.0, 0.295, 1.00, 1.60, 0.59, true);

    bool ok = false;
    do {
      const double deck_pick_y = (box_in_base.y() >= 0.0) ? std::max(box_in_base.y(), 0.11)
                                                          : std::min(box_in_base.y(), -0.11);
      if (!moveGripper(0.0)) break;
      if (!moveArmToJointTarget(ready_deck_joints_, "ready_deck_pick")) break;
      if (!moveArmToTcpPose(box_in_base.x(), deck_pick_y, box_in_base.z() + 0.22,
                            "deck_pre_grasp", ready_deck_joints_)) break;
      if (!moveArmToTcpPose(box_in_base.x(), deck_pick_y, box_in_base.z() + 0.045,
                            "deck_grasp", ready_deck_joints_)) break;

      if (!moveGripper(0.022)) break;
      attachBoxToLink(order.box_entity, "ur_wrist_3_link");
      sleepSeconds(0.15);

      if (!moveArmToTcpPose(box_in_base.x(), deck_pick_y, box_in_base.z() + 0.22,
                            "deck_lift", ready_deck_joints_)) break;
      if (!moveArmToJointTarget(ready_deck_joints_, "ready_deck_lift")) break;
      if (!moveArmToJointTarget(ready_rack_joints_, "ready_drop_swing")) break;

      if (!moveArmToTcpPose(drop_in_base.x(), drop_in_base.y(), drop_in_base.z() + 0.16,
                            "drop_pre_place", ready_rack_joints_)) break;
      if (!moveArmToTcpPose(drop_in_base.x(), drop_in_base.y(), drop_in_base.z() + 0.045,
                            "drop_place", ready_rack_joints_)) break;

      detachBox(order.box_entity);
      if (!moveGripper(0.0)) break;
      sleepSeconds(0.35);  // Let box settle naturally onto Drop_Station under gravity

      moveArmToTcpPose(drop_in_base.x(), drop_in_base.y(), drop_in_base.z() + 0.18,
                       "drop_retreat", ready_rack_joints_);
      ok = moveArmToJointTarget(home_stow_joints_, "home_stow");
    } while (false);

    publishStationCollisionBox("docked_drop_table", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false);
    return ok;
  }

  bool getCurrentArmJoints(std::vector<double> &out_joints) {
    std::lock_guard<std::mutex> lock(js_mutex_);
    if (!has_joint_state_) {
      return false;
    }
    out_joints.assign(arm_joint_names_.size(), 0.0);
    for (std::size_t i = 0; i < arm_joint_names_.size(); ++i) {
      auto it = std::find(latest_joint_state_.name.begin(),
                          latest_joint_state_.name.end(), arm_joint_names_[i]);
      if (it == latest_joint_state_.name.end()) {
        return false;
      }
      const auto idx = static_cast<std::size_t>(
          std::distance(latest_joint_state_.name.begin(), it));
      if (idx >= latest_joint_state_.position.size()) {
        return false;
      }
      out_joints[i] = latest_joint_state_.position[idx];
    }
    return true;
  }

  static double jointDistanceSq(const std::vector<double> &a,
                                const std::vector<double> &b) {
    double sum = 0.0;
    for (std::size_t i = 0; i < std::min(a.size(), b.size()); ++i) {
      const double d = a[i] - b[i];
      sum += d * d;
    }
    return sum;
  }

  bool solveTcpIK(double x, double y, double z,
                  const std::vector<double> &seed_joints,
                  std::vector<double> &solution_joints) {
    if (!ik_client_->wait_for_service(std::chrono::seconds(10))) {
      RCLCPP_ERROR(this->get_logger(), "MoveIt service '/compute_ik' not available!");
      return false;
    }

    // Prefer current live arm joints first so consecutive waypoints (pre-place -> place)
    // stay on the exact same continuous IK branch with minimal joint motion.
    std::vector<double> ref_joints = seed_joints;
    std::vector<double> current_joints;
    std::vector<std::vector<double>> candidate_seeds;
    if (getCurrentArmJoints(current_joints)) {
      ref_joints = current_joints;
      candidate_seeds.push_back(current_joints);
    }
    candidate_seeds.push_back(seed_joints);
    candidate_seeds.push_back({0.7, -1.35, 1.85, -2.07, -1.5708, 0.0});
    candidate_seeds.push_back({-0.7, -1.35, 1.85, -2.07, -1.5708, 0.0});
    candidate_seeds.push_back({2.5, -1.35, 1.85, -2.07, -1.5708, 0.0});
    candidate_seeds.push_back({-2.5, -1.35, 1.85, -2.07, -1.5708, 0.0});

    const std::vector<double> candidate_yaws = {0.0, M_PI / 2.0, -M_PI / 2.0, M_PI};

    bool found_any = false;
    double best_dist_sq = 1e9;
    std::vector<double> best_sol;

    for (std::size_t s_idx = 0; s_idx < candidate_seeds.size(); ++s_idx) {
      const auto &seed = candidate_seeds[s_idx];
      for (double tool_yaw : candidate_yaws) {
        tf2::Quaternion q_down;
        q_down.setRPY(M_PI, 0.0, tool_yaw);

        auto req = std::make_shared<GetPositionIK::Request>();
        req->ik_request.group_name = arm_group_name_;
        req->ik_request.ik_link_name = tcp_frame_;
        req->ik_request.avoid_collisions = true;
        req->ik_request.timeout.sec = 0;
        req->ik_request.timeout.nanosec = 100000000;  // 0.10 s per attempt

        req->ik_request.robot_state.joint_state.name = arm_joint_names_;
        req->ik_request.robot_state.joint_state.position = seed;

        req->ik_request.pose_stamped.header.frame_id = base_frame_;
        req->ik_request.pose_stamped.header.stamp = this->get_clock()->now();
        req->ik_request.pose_stamped.pose.position.x = x;
        req->ik_request.pose_stamped.pose.position.y = y;
        req->ik_request.pose_stamped.pose.position.z = z;
        req->ik_request.pose_stamped.pose.orientation.x = q_down.x();
        req->ik_request.pose_stamped.pose.orientation.y = q_down.y();
        req->ik_request.pose_stamped.pose.orientation.z = q_down.z();
        req->ik_request.pose_stamped.pose.orientation.w = q_down.w();

        auto fut = ik_client_->async_send_request(req);
        if (fut.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
          continue;
        }
        auto res = fut.get();
        if (!res || res->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
          continue;
        }

        std::vector<double> cand(arm_joint_names_.size(), 0.0);
        const auto &sol_names = res->solution.joint_state.name;
        const auto &sol_pos = res->solution.joint_state.position;
        bool all_found = true;
        for (std::size_t i = 0; i < arm_joint_names_.size(); ++i) {
          auto it = std::find(sol_names.begin(), sol_names.end(), arm_joint_names_[i]);
          if (it == sol_names.end()) {
            all_found = false;
            break;
          }
          cand[i] = sol_pos[static_cast<std::size_t>(std::distance(sol_names.begin(), it))];
        }
        if (all_found) {
          // Unwrap revolute joints by +-2*pi to nearest equivalent angle within safe bounds
          // so MoveIt never executes destructive 360-deg unwinds or hits +-2*pi joint limits.
          constexpr double kTwoPi = 2.0 * M_PI;
          for (std::size_t i = 0; i < cand.size(); ++i) {
            if (i == 2) continue;  // elbow_joint range is [-pi, +pi]
            const double lo = (i == 1) ? -3.8 : -5.8;
            const double hi = (i == 1) ? 0.6 : 5.8;
            while (cand[i] - ref_joints[i] > M_PI && cand[i] - kTwoPi >= lo) {
              cand[i] -= kTwoPi;
            }
            while (cand[i] - ref_joints[i] < -M_PI && cand[i] + kTwoPi <= hi) {
              cand[i] += kTwoPi;
            }
          }
          // Preserve current elbow branch continuity (only prefer elbow-up when starting
          // from an elbow-up state so consecutive pre-grasp -> grasp stays smooth)
          const bool ref_elbow_up = (ref_joints.size() > 2 && ref_joints[2] >= 0.0);
          const bool cand_elbow_up = (cand[1] < -0.05 && cand[2] > 0.05);
          const bool same_branch = (ref_elbow_up == (cand[2] >= 0.0));
          const double penalty =
              (same_branch ? 0.0 : 50.0) + ((ref_elbow_up && !cand_elbow_up) ? 20.0 : 0.0);
          const double d2 = jointDistanceSq(cand, ref_joints) + penalty;
          if (d2 < best_dist_sq) {
            best_dist_sq = d2;
            best_sol = cand;
            found_any = true;
          }
        }
      }
      // If we already found a nearby solution from the current live state, stop early
      if (found_any && best_dist_sq < 2.5) {
        break;
      }
    }

    if (found_any) {
      solution_joints = best_sol;
      RCLCPP_INFO(this->get_logger(),
                  "[IK] TCP=(%.2f,%.2f,%.2f) -> q=[%.2f, %.2f, %.2f, %.2f, %.2f, %.2f] (d2=%.2f)",
                  x, y, z, best_sol[0], best_sol[1], best_sol[2], best_sol[3],
                  best_sol[4], best_sol[5], best_dist_sq);
      return true;
    }

    RCLCPP_ERROR(this->get_logger(),
                 "MoveIt IK failed for TCP=(%.3f, %.3f, %.3f) in %s across all yaw/seed candidates",
                 x, y, z, base_frame_.c_str());
    return false;
  }

  bool moveArmToTcpPose(double x, double y, double z, const std::string &label,
                        const std::vector<double> &seed_joints) {
    std::vector<double> ik_joints;
    if (!solveTcpIK(x, y, z, seed_joints, ik_joints)) {
      return false;
    }
    return moveArmToJointTarget(ik_joints, label);
  }

  bool moveArmToJointTarget(const std::vector<double> &target_joints,
                            const std::string &label) {
    return executeMoveGroupJointGoal(arm_group_name_, arm_joint_names_, target_joints,
                                     arm_vel_scale_, arm_acc_scale_, label);
  }

  bool moveGripper(double finger_pos) {
    return executeMoveGroupJointGoal(
        gripper_group_name_, gripper_joint_names_, {finger_pos, finger_pos},
        1.0, 1.0, finger_pos > 0.01 ? "gripper_close" : "gripper_open");
  }

  bool executeMoveGroupJointGoal(const std::string &group_name,
                                 const std::vector<std::string> &joint_names,
                                 const std::vector<double> &joint_positions,
                                 double vel_scale, double acc_scale,
                                 const std::string &label) {
    if (!move_group_client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(this->get_logger(),
                   "MoveIt 2 action server '/move_action' not available!");
      return false;
    }

    MoveGroup::Goal goal;
    goal.request.group_name = group_name;
    goal.request.num_planning_attempts = 5;
    goal.request.allowed_planning_time = 5.0;
    goal.request.max_velocity_scaling_factor = vel_scale;
    goal.request.max_acceleration_scaling_factor = acc_scale;

    moveit_msgs::msg::Constraints jc_list;
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
      moveit_msgs::msg::JointConstraint jc;
      jc.joint_name = joint_names[i];
      jc.position = joint_positions[i];
      jc.tolerance_above = 0.01;
      jc.tolerance_below = 0.01;
      jc.weight = 1.0;
      jc_list.joint_constraints.push_back(jc);
    }
    goal.request.goal_constraints.push_back(jc_list);

    goal.planning_options.plan_only = false;
    goal.planning_options.replan = true;
    goal.planning_options.replan_attempts = 2;

    // Retry up to 2 times in case OMPL shortcutting produces a transient postprocessing glitch
    for (int attempt = 1; attempt <= 2; ++attempt) {
      RCLCPP_INFO(this->get_logger(), "[MoveIt] Planning & executing [%s] (%s, try %d)...",
                  label.c_str(), group_name.c_str(), attempt);

      auto send_fut = move_group_client_->async_send_goal(goal);
      if (send_fut.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
        RCLCPP_ERROR(this->get_logger(), "Timed out sending MoveIt goal [%s]", label.c_str());
        return false;
      }
      auto gh = send_fut.get();
      if (!gh) {
        RCLCPP_ERROR(this->get_logger(), "MoveIt goal [%s] rejected", label.c_str());
        return false;
      }

      auto res_fut = move_group_client_->async_get_result(gh);
      if (res_fut.wait_for(std::chrono::seconds(30)) != std::future_status::ready) {
        RCLCPP_ERROR(this->get_logger(), "MoveIt goal [%s] execution timed out", label.c_str());
        move_group_client_->async_cancel_goal(gh);
        return false;
      }

      auto wrapped = res_fut.get();
      if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
          wrapped.result->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
        return true;
      }

      RCLCPP_WARN(this->get_logger(),
                  "MoveIt goal [%s] attempt %d failed (action=%d, moveit=%d)",
                  label.c_str(), attempt, static_cast<int>(wrapped.code),
                  wrapped.result ? wrapped.result->error_code.val : -999);
      sleepSeconds(0.2);
    }
    return false;
  }

  // ===========================================================================
  // Gazebo Entity State & Coordinate Utilities
  // ===========================================================================
  bool getEntityWorldPose(const std::string &entity_name,
                          geometry_msgs::msg::Pose &out_pose) {
    if (!get_state_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_ERROR(this->get_logger(),
                   "Service '/gazebo/get_entity_state' not available!");
      return false;
    }

    auto req = std::make_shared<GetEntityState::Request>();
    req->name = entity_name;
    req->reference_frame = "world";

    auto future = get_state_client_->async_send_request(req);
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      return false;
    }
    auto res = future.get();
    if (!res || !res->success) {
      return false;
    }
    out_pose = res->state.pose;
    return true;
  }

  bool worldPointToBase(const tf2::Vector3 &world_pt, tf2::Vector3 &out_base_pt) {
    geometry_msgs::msg::Pose robot_pose;
    if (!getEntityWorldPose(robot_entity_, robot_pose)) {
      return false;
    }
    const tf2::Quaternion q_r(robot_pose.orientation.x, robot_pose.orientation.y,
                              robot_pose.orientation.z, robot_pose.orientation.w);
    const tf2::Vector3 p_r(robot_pose.position.x, robot_pose.position.y,
                           robot_pose.position.z);
    out_base_pt = tf2::quatRotate(q_r.inverse(), world_pt - p_r);
    return true;
  }

  bool getEntityPositionInBase(const std::string &entity_name,
                               tf2::Vector3 &out_base_pt) {
    geometry_msgs::msg::Pose entity_pose;
    if (!getEntityWorldPose(entity_name, entity_pose)) {
      return false;
    }
    return worldPointToBase(
        tf2::Vector3(entity_pose.position.x, entity_pose.position.y,
                     entity_pose.position.z),
        out_base_pt);
  }

  bool placeBoxOnCargoDeck(const std::string &box_name) {
    geometry_msgs::msg::Pose robot_pose;
    if (!getEntityWorldPose(robot_entity_, robot_pose)) {
      return false;
    }

    const tf2::Quaternion q_r(robot_pose.orientation.x, robot_pose.orientation.y,
                              robot_pose.orientation.z, robot_pose.orientation.w);
    const tf2::Vector3 p_r(robot_pose.position.x, robot_pose.position.y,
                           robot_pose.position.z);
    const tf2::Vector3 local_offset(cargo_deck_offset_x_, cargo_deck_offset_y_,
                                    cargo_deck_offset_z_);
    const tf2::Vector3 world_pos = p_r + tf2::quatRotate(q_r, local_offset);

    return setEntityWorldPoseRaw(box_name, world_pos, q_r);
  }

  bool setEntityWorldPose(const std::string &entity_name, const Pose3D &pose) {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, pose.yaw);
    return setEntityWorldPoseRaw(entity_name, tf2::Vector3(pose.x, pose.y, pose.z), q);
  }

  bool setEntityWorldPoseRaw(const std::string &entity_name,
                             const tf2::Vector3 &pos,
                             const tf2::Quaternion &q) {
    if (!set_state_client_->wait_for_service(std::chrono::seconds(2))) {
      return false;
    }
    auto req = std::make_shared<SetEntityState::Request>();
    req->state.name = entity_name;
    req->state.reference_frame = "world";
    req->state.pose.position.x = pos.x();
    req->state.pose.position.y = pos.y();
    req->state.pose.position.z = pos.z();
    req->state.pose.orientation.x = q.x();
    req->state.pose.orientation.y = q.y();
    req->state.pose.orientation.z = q.z();
    req->state.pose.orientation.w = q.w();

    auto future = set_state_client_->async_send_request(req);
    if (future.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
      return false;
    }
    auto res = future.get();
    return res && res->success;
  }

  void attachBoxToLink(const std::string &box_name, const std::string &parent_link) {
    if (box_name.empty()) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = "ATTACH:" + box_name + ":" + robot_entity_ + ":" + parent_link;
    attach_pub_->publish(msg);
    sleepSeconds(0.10);
  }

  void detachBox(const std::string &box_name) {
    if (box_name.empty()) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = "DETACH:" + box_name;
    attach_pub_->publish(msg);
    sleepSeconds(0.10);
  }

  void setHeldBox(const std::string &box_name) {
    std::lock_guard<std::mutex> lock(carry_mutex_);
    held_box_ = box_name;
  }

  void setCarryingBox(const std::string &box_name) {
    std::lock_guard<std::mutex> lock(carry_mutex_);
    carrying_box_ = box_name;
  }

  void boxSyncCallback() {
    if (shutting_down_.load()) {
      return;
    }
    std::string held;
    std::string carried;
    {
      std::lock_guard<std::mutex> lock(carry_mutex_);
      held = held_box_;
      carried = carrying_box_;
    }

    if (!held.empty()) {
      // Keep grasped box locked cleanly between moving UR5e gripper fingertips
      try {
        auto tf_tcp = tf_buffer_->lookupTransform(base_frame_, tcp_frame_, tf2::TimePointZero);
        geometry_msgs::msg::Pose robot_pose;
        if (!getEntityWorldPose(robot_entity_, robot_pose)) {
          return;
        }
        const tf2::Quaternion q_r(robot_pose.orientation.x, robot_pose.orientation.y,
                                  robot_pose.orientation.z, robot_pose.orientation.w);
        const tf2::Vector3 p_r(robot_pose.position.x, robot_pose.position.y,
                               robot_pose.position.z);
        const tf2::Quaternion q_tcp(tf_tcp.transform.rotation.x,
                                    tf_tcp.transform.rotation.y,
                                    tf_tcp.transform.rotation.z,
                                    tf_tcp.transform.rotation.w);
        // Offset 3.0cm outward along TCP +Z so 16cm box clears gripper_base_link palm collision
        const tf2::Vector3 p_tcp(tf_tcp.transform.translation.x,
                                 tf_tcp.transform.translation.y,
                                 tf_tcp.transform.translation.z);
        const tf2::Vector3 p_box_in_base =
            p_tcp + tf2::quatRotate(q_tcp, tf2::Vector3(0.0, 0.0, 0.030));
        const tf2::Vector3 world_pos = p_r + tf2::quatRotate(q_r, p_box_in_base);
        setEntityWorldPoseRaw(held, world_pos, q_r);
      } catch (const tf2::TransformException &) {
        // Skip tick if TF is briefly unavailable
      }
      return;
    }

    if (keep_box_attached_ && !carried.empty()) {
      placeBoxOnCargoDeck(carried);
    }
  }

  void sleepSeconds(double seconds) {
    const auto total = std::chrono::milliseconds(static_cast<int64_t>(seconds * 1000.0));
    const auto end = std::chrono::steady_clock::now() + total;
    while (rclcpp::ok() && !shutting_down_.load() &&
           std::chrono::steady_clock::now() < end) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }

  std::string robot_entity_;
  std::string map_frame_;
  std::string base_frame_;
  std::string tcp_frame_;
  std::string order_topic_;
  std::string status_topic_;
  std::string pick_place_mode_;
  std::string arm_group_name_;
  std::string gripper_group_name_;
  bool keep_box_attached_{false};
  bool return_home_after_drop_{false};

  double arm_vel_scale_{0.5};
  double arm_acc_scale_{0.5};
  double cargo_deck_offset_x_{0.0};
  double cargo_deck_offset_y_{0.0};
  double cargo_deck_offset_z_{0.420};
  double load_dwell_sec_{1.0};
  double unload_dwell_sec_{1.0};
  double nav_timeout_sec_{90.0};

  Pose2D home_pose_;
  Pose2D rack_a_dock_;
  Pose2D rack_b_dock_;
  Pose2D drop_station_dock_;
  Pose3D drop_slot_a_;
  Pose3D drop_slot_b_;

  std::vector<std::string> arm_joint_names_;
  std::vector<std::string> gripper_joint_names_;
  std::vector<double> home_stow_joints_;
  std::vector<double> ready_rack_joints_;
  std::vector<double> ready_deck_joints_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::CallbackGroup::SharedPtr client_cb_group_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_action_client_;
  rclcpp_action::Client<MoveGroup>::SharedPtr move_group_client_;
  rclcpp::Client<GetPositionIK>::SharedPtr ik_client_;
  rclcpp::Client<GetEntityState>::SharedPtr get_state_client_;
  rclcpp::Client<SetEntityState>::SharedPtr set_state_client_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr attach_pub_;
  rclcpp::Publisher<moveit_msgs::msg::CollisionObject>::SharedPtr collision_obj_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr order_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::TimerBase::SharedPtr sync_timer_;

  std::mutex js_mutex_;
  sensor_msgs::msg::JointState latest_joint_state_;
  bool has_joint_state_{false};

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::queue<LogisticsOrder> order_queue_;

  std::mutex carry_mutex_;
  std::string held_box_;
  std::string carrying_box_;

  std::atomic<bool> shutting_down_{false};
  std::thread worker_thread_;
};

}  // namespace diff_drive_lab

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<diff_drive_lab::LogisticsTaskManagerNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
