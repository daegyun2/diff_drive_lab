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
#include <unordered_map>
#include <vector>

#include "gazebo_msgs/srv/get_entity_state.hpp"
#include "gazebo_msgs/srv/set_entity_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"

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
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using GetEntityState = gazebo_msgs::srv::GetEntityState;
  using SetEntityState = gazebo_msgs::srv::SetEntityState;

  LogisticsTaskManagerNode() : Node("logistics_task_manager") {
    // Declare general parameters
    robot_entity_ = this->declare_parameter<std::string>("robot_entity", "u_shaped_ammr");
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    order_topic_ = this->declare_parameter<std::string>("order_topic", "/logistics/order");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "/logistics/status");
    pick_place_mode_ = this->declare_parameter<std::string>("pick_place_mode", "logical");
    keep_box_attached_ = this->declare_parameter<bool>("keep_box_attached", false);
    return_home_after_drop_ = this->declare_parameter<bool>("return_home_after_drop", false);

    // Cargo deck placement offset in robot base_link frame:
    // cargo_deck top surface Z=0.335m + box half-height 0.080m + 0.005m gentle clearance
    cargo_deck_offset_x_ = this->declare_parameter<double>("cargo_deck_offset_x", 0.0);
    cargo_deck_offset_y_ = this->declare_parameter<double>("cargo_deck_offset_y", 0.0);
    cargo_deck_offset_z_ = this->declare_parameter<double>("cargo_deck_offset_z", 0.420);

    load_dwell_sec_ = this->declare_parameter<double>("load_dwell_sec", 1.5);
    unload_dwell_sec_ = this->declare_parameter<double>("unload_dwell_sec", 1.5);
    nav_timeout_sec_ = this->declare_parameter<double>("nav_timeout_sec", 90.0);

    // Docking poses (x, y, yaw_rad)
    home_pose_ = declarePose2D("dock_poses.home", {0.0, 0.0, 0.0});
    rack_a_dock_ = declarePose2D("dock_poses.rack_a", {-2.50, 2.40, -M_PI / 2.0});
    rack_b_dock_ = declarePose2D("dock_poses.rack_b", {2.50, 2.40, -M_PI / 2.0});
    drop_station_dock_ = declarePose2D("dock_poses.drop_station", {3.00, -2.30, M_PI / 2.0});

    // Drop slots on Drop_Station top deck (top surface Z=0.600m + box half-height 0.080m + 0.005m)
    drop_slot_a_ = declarePose3D("drop_slots.target_box_1", {2.75, -3.35, 0.685, 0.0});
    drop_slot_b_ = declarePose3D("drop_slots.target_box_2", {3.25, -3.35, 0.685, 0.0});

    // Dedicated reentrant callback group for service & action clients
    client_cb_group_ =
        this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    nav_action_client_ = rclcpp_action::create_client<NavigateToPose>(
        this, "navigate_to_pose", client_cb_group_);
    get_state_client_ = this->create_client<GetEntityState>(
        "/gazebo/get_entity_state", rmw_qos_profile_services_default, client_cb_group_);
    set_state_client_ = this->create_client<SetEntityState>(
        "/gazebo/set_entity_state", rmw_qos_profile_services_default, client_cb_group_);

    status_pub_ = this->create_publisher<std_msgs::msg::String>(status_topic_, 10);
    order_sub_ = this->create_subscription<std_msgs::msg::String>(
        order_topic_, 10,
        std::bind(&LogisticsTaskManagerNode::orderCallback, this, std::placeholders::_1));

    // Optional logical attachment sync timer when keep_box_attached is enabled
    if (keep_box_attached_) {
      attach_timer_ = this->create_wall_timer(
          std::chrono::milliseconds(100),
          std::bind(&LogisticsTaskManagerNode::attachSyncCallback, this),
          client_cb_group_);
    }

    worker_thread_ = std::thread(&LogisticsTaskManagerNode::orderWorkerLoop, this);

    publishStatus("IDLE");
    RCLCPP_INFO(
        this->get_logger(),
        "LogisticsTaskManagerNode ready. Listening on '%s' "
        "(orders: 'Rack_A'/'target_box_1', 'Rack_B'/'target_box_2', 'HOME'; "
        "mode='%s', keep_box_attached=%s)",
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
    // Trim leading/trailing whitespace and convert to lowercase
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

    // Step 2: Load target box onto AMMR central cargo_deck
    // (Logical Gazebo state in Milestone 3; extensible to MoveIt 2 in Milestone 4)
    publishStatus("LOADING_CARGO (" + order.box_entity + ")");
    if (!executePickAction(order)) {
      publishStatus("ORDER_FAILED_LOADING (" + order.box_entity + ")");
      publishStatus("IDLE");
      return;
    }

    // Step 3: Autonomous Nav2 navigation to Drop_Station docking pose
    publishStatus("NAVIGATING_TO_DROP (Drop_Station)");
    if (!navigateToPose(drop_station_dock_, "Drop_Station")) {
      setCarryingBox("");
      publishStatus("ORDER_FAILED_NAV_DROP (" + order.box_entity + ")");
      publishStatus("IDLE");
      return;
    }

    // Step 4: Unload target box onto Drop_Station receiving deck
    publishStatus("UNLOADING_CARGO (" + order.box_entity + ")");
    if (!executePlaceAction(order)) {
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

  bool executePickAction(const LogisticsOrder &order) {
    // Milestone 3: Logical loading via Gazebo Classic entity state service
    // Milestone 4 hook: branch on pick_place_mode_ == "moveit"
    sleepSeconds(load_dwell_sec_ * 0.5);

    if (!placeBoxOnCargoDeck(order.box_entity)) {
      return false;
    }

    setCarryingBox(order.box_entity);
    sleepSeconds(load_dwell_sec_ * 0.5);
    return true;
  }

  bool executePlaceAction(const LogisticsOrder &order) {
    // Release logical carry before moving box onto Drop_Station deck
    setCarryingBox("");
    sleepSeconds(unload_dwell_sec_ * 0.5);

    if (!setEntityWorldPose(order.box_entity, order.drop_slot)) {
      return false;
    }

    sleepSeconds(unload_dwell_sec_ * 0.5);
    return true;
  }

  bool getRobotWorldPose(geometry_msgs::msg::Pose &out_pose) {
    if (!get_state_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_ERROR(this->get_logger(),
                   "Service '/gazebo/get_entity_state' not available!");
      return false;
    }

    auto req = std::make_shared<GetEntityState::Request>();
    req->name = robot_entity_;
    req->reference_frame = "world";

    auto future = get_state_client_->async_send_request(req);
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(this->get_logger(), "Timed out calling /gazebo/get_entity_state");
      return false;
    }

    auto res = future.get();
    if (!res || !res->success) {
      RCLCPP_ERROR(this->get_logger(),
                   "Failed to get Gazebo entity state for '%s'",
                   robot_entity_.c_str());
      return false;
    }

    out_pose = res->state.pose;
    return true;
  }

  bool placeBoxOnCargoDeck(const std::string &box_name) {
    geometry_msgs::msg::Pose robot_pose;
    if (!getRobotWorldPose(robot_pose)) {
      return false;
    }

    const tf2::Quaternion q_r(robot_pose.orientation.x, robot_pose.orientation.y,
                              robot_pose.orientation.z, robot_pose.orientation.w);
    const tf2::Vector3 p_r(robot_pose.position.x, robot_pose.position.y,
                           robot_pose.position.z);
    const tf2::Vector3 local_offset(cargo_deck_offset_x_, cargo_deck_offset_y_,
                                    cargo_deck_offset_z_);
    const tf2::Vector3 world_pos = p_r + tf2::quatRotate(q_r, local_offset);

    if (!set_state_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_ERROR(this->get_logger(),
                   "Service '/gazebo/set_entity_state' not available!");
      return false;
    }

    auto req = std::make_shared<SetEntityState::Request>();
    req->state.name = box_name;
    req->state.reference_frame = "world";
    req->state.pose.position.x = world_pos.x();
    req->state.pose.position.y = world_pos.y();
    req->state.pose.position.z = world_pos.z();
    req->state.pose.orientation = robot_pose.orientation;
    // Zero linear & angular velocity so box settles gently onto cargo_deck
    req->state.twist.linear.x = 0.0;
    req->state.twist.linear.y = 0.0;
    req->state.twist.linear.z = 0.0;
    req->state.twist.angular.x = 0.0;
    req->state.twist.angular.y = 0.0;
    req->state.twist.angular.z = 0.0;

    auto future = set_state_client_->async_send_request(req);
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(this->get_logger(),
                   "Timed out calling /gazebo/set_entity_state for '%s'",
                   box_name.c_str());
      return false;
    }

    auto res = future.get();
    if (!res || !res->success) {
      RCLCPP_ERROR(this->get_logger(), "Failed to place '%s' on cargo_deck",
                   box_name.c_str());
      return false;
    }

    RCLCPP_INFO(this->get_logger(),
                "Loaded '%s' onto cargo_deck at world (%.3f, %.3f, %.3f)",
                box_name.c_str(), world_pos.x(), world_pos.y(), world_pos.z());
    return true;
  }

  bool setEntityWorldPose(const std::string &entity_name, const Pose3D &pose) {
    if (!set_state_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_ERROR(this->get_logger(),
                   "Service '/gazebo/set_entity_state' not available!");
      return false;
    }

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, pose.yaw);

    auto req = std::make_shared<SetEntityState::Request>();
    req->state.name = entity_name;
    req->state.reference_frame = "world";
    req->state.pose.position.x = pose.x;
    req->state.pose.position.y = pose.y;
    req->state.pose.position.z = pose.z;
    req->state.pose.orientation.x = q.x();
    req->state.pose.orientation.y = q.y();
    req->state.pose.orientation.z = q.z();
    req->state.pose.orientation.w = q.w();
    req->state.twist.linear.x = 0.0;
    req->state.twist.linear.y = 0.0;
    req->state.twist.linear.z = 0.0;
    req->state.twist.angular.x = 0.0;
    req->state.twist.angular.y = 0.0;
    req->state.twist.angular.z = 0.0;

    auto future = set_state_client_->async_send_request(req);
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(this->get_logger(),
                   "Timed out unloading '%s' to Drop_Station", entity_name.c_str());
      return false;
    }

    auto res = future.get();
    if (!res || !res->success) {
      RCLCPP_ERROR(this->get_logger(),
                   "Failed to unload '%s' onto Drop_Station", entity_name.c_str());
      return false;
    }

    RCLCPP_INFO(this->get_logger(),
                "Unloaded '%s' onto Drop_Station at (%.3f, %.3f, %.3f)",
                entity_name.c_str(), pose.x, pose.y, pose.z);
    return true;
  }

  void setCarryingBox(const std::string &box_name) {
    std::lock_guard<std::mutex> lock(carry_mutex_);
    carrying_box_ = box_name;
  }

  void attachSyncCallback() {
    std::string box_name;
    {
      std::lock_guard<std::mutex> lock(carry_mutex_);
      box_name = carrying_box_;
    }
    if (box_name.empty() || shutting_down_.load()) {
      return;
    }
    // Keep carried box aligned with cargo_deck when keep_box_attached=true
    placeBoxOnCargoDeck(box_name);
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
  std::string order_topic_;
  std::string status_topic_;
  std::string pick_place_mode_;
  bool keep_box_attached_{false};
  bool return_home_after_drop_{false};

  double cargo_deck_offset_x_{0.0};
  double cargo_deck_offset_y_{0.0};
  double cargo_deck_offset_z_{0.420};
  double load_dwell_sec_{1.5};
  double unload_dwell_sec_{1.5};
  double nav_timeout_sec_{90.0};

  Pose2D home_pose_;
  Pose2D rack_a_dock_;
  Pose2D rack_b_dock_;
  Pose2D drop_station_dock_;
  Pose3D drop_slot_a_;
  Pose3D drop_slot_b_;

  rclcpp::CallbackGroup::SharedPtr client_cb_group_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_action_client_;
  rclcpp::Client<GetEntityState>::SharedPtr get_state_client_;
  rclcpp::Client<SetEntityState>::SharedPtr set_state_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr order_sub_;
  rclcpp::TimerBase::SharedPtr attach_timer_;

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::queue<LogisticsOrder> order_queue_;

  std::mutex carry_mutex_;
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
